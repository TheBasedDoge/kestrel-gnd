// Race Mode score + ladder (radio/race_mode.hpp): loss-first score,
// margin never down-steps alone, fast down / slow up with dwell and
// backoff, RACE locked, score-absent holds/releases to R1, OFF is no rung.
#include "radio/race_mode.hpp"

#include <cmath>
#include <cstdio>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

using race::Ladder;
using race::Mode;
using race::Sample;

static Sample clean() { Sample s; s.valid = true; s.d_known = 30; return s; }
static Sample lossy(uint32_t resent, uint32_t stall = 0) {
    Sample s; s.valid = true; s.d_known = 30; s.d_resent = resent; s.d_stall = stall;
    return s;
}
static Sample with_margin(double m) { Sample s = clean(); s.margin_db = m; return s; }
// Valid margin, no delivery sample (resend map absent).
static Sample margin_only(double m) { Sample s; s.margin_db = m; return s; }
// Tick clean samples for ms of simulated time from t; returns new t.
static uint64_t run_clean(Ladder& l, uint64_t t, uint64_t ms) {
    for (uint64_t end = t + ms; t < end; t += 100) l.tick(clean(), true, t);
    return t;
}

int main() {
    // Score math: clean is 0; margin alone caps at 10 (< R1's 15);
    // FEC at normal 5% barely corroborates; loss dominates.
    CHECK(race::score_window(0, 0, 0.0, 99) == 0);
    CHECK(race::score_window(0, 0, 0.0, -5) == 10.0);
    CHECK(race::score_window(0, 0, 0.05, 99) < 3.0);
    CHECK(race::score_window(0.25, 0, 0.0, 99) == 55.0);
    CHECK(race::score_window(0, 0.05, 0.0, 99) == 35.0);
    CHECK(race::score_window(1, 1, 1, -5) == 100.0);
    // Margin table: MCS 8 down at 14.2 dB, MCS 0 at 2.6.
    CHECK(std::fabs(race::margin_db(20.0, 8) - 5.8) < 1e-9);
    CHECK(std::fabs(race::margin_db(2.6, 0)) < 1e-9);
    CHECK(race::margin_db(20.0, -2) > 90);

    // OFF: no rung, ticking changes nothing.
    {
        Ladder l;
        CHECK(l.rung() == -1);
        for (uint64_t t = 0; t < 5000; t += 100)
            CHECK(!l.tick(lossy(30, 30), true, t).changed);
        CHECK(l.rung() == -1);
    }
    // AUTO starts at R2, walks up one rung per dwell on clean proof.
    {
        Ladder l;
        auto e = l.set_mode(Mode::Auto, 0);
        CHECK(e.changed && l.rung() == 2);
        uint64_t t = run_clean(l, 100, 9900);
        CHECK(l.rung() == 2);               // dwell not yet served
        t = run_clean(l, t, 200);
        CHECK(l.rung() == 1);               // one rung up
        t = run_clean(l, t, 9700);
        CHECK(l.rung() == 1);               // next dwell
        t = run_clean(l, t, 200);
        CHECK(l.rung() == 0);
        t = run_clean(l, t, 5100);          // rung-change inhibit served
        // A fade: heavy loss down-steps skipping R1, but R2
        // confirms over 3 windows first (run 34) - the first
        // two windows hold R0, the third steps.
        e = l.tick(lossy(15), true, t);
        CHECK(!e.changed && l.rung() == 0 && l.r2_confirm() == 1);
        e = l.tick(lossy(15), true, t + 100);
        CHECK(!e.changed && l.rung() == 0 && l.r2_confirm() == 2);
        e = l.tick(lossy(15), true, t + 200);
        CHECK(e.changed && l.rung() == 2);
    }
    // Stall rate alone forces R2; moderate loss only R1.
    {
        Ladder l;
        l.set_mode(Mode::Race, 0);
        CHECK(l.rung() == 0);
        // RACE locked: even collapse does not move it, score still reads.
        for (uint64_t t = 100; t < 2000; t += 100) l.tick(lossy(30, 30), true, t);
        CHECK(l.rung() == 0 && l.fast_score() >= 90);
        l.set_mode(Mode::Auto, 2000);
        uint64_t t = run_clean(l, 2100, 20200);
        CHECK(l.rung() == 0);
        t = run_clean(l, t, 5100);          // rung-change inhibit served
        // 3 resent / 30 known = 10%: score 22 -> R1, not R2.
        l.tick(lossy(3), true, t);
        l.tick(lossy(3), true, t + 100);
        CHECK(l.rung() == 1);
        // 1 stall / 30 = 3.3% > 2%: R2 after 3 confirming
        // windows (run 34); R1 holds while confirming. The R1
        // step above also starts the 5 s rung-change inhibit,
        // so confirmation completes inside it and the step
        // lands when the inhibit lifts.
        for (int i = 0; i < 3; i++) l.tick(lossy(0, 1), true, t + 200 + i * 100);
        CHECK(l.rung() == 1);               // confirmed but inhibited
        for (uint64_t tt = t + 500; tt <= t + 5100; tt += 100)
            l.tick(lossy(0, 1), true, tt);
        CHECK(l.rung() == 2);               // inhibit lifted, sustained fade steps
    }
    // Failed up-step doubles the dwell.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);
        CHECK(l.rung() == 1);
        // Fail within 15 s: confirmation + 5 s inhibit (run 34)
        // delay the down-step, sustained loss still lands it.
        for (uint64_t tt = t; tt <= t + 5100; tt += 100)
            l.tick(lossy(15), true, tt);
        CHECK(l.rung() == 2);
        t = run_clean(l, t + 5200, 10100);
        CHECK(l.rung() == 2);               // doubled dwell (20 s)
        t = run_clean(l, t, 10100);
        CHECK(l.rung() == 1);
    }
    // Score absent while linked: hold briefly, then R2; outage holds.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 20200);
        CHECK(l.rung() == 0);
        Sample bad;  // invalid: absent != bad
        for (int i = 0; i < 5; i++) l.tick(bad, true, t += 100);
        CHECK(l.rung() == 0);               // grace: hold
        for (int i = 0; i < 60; i++) l.tick(bad, true, t += 100);
        CHECK(l.rung() == 1);               // persistent: toward R1, never blind R0/R2-stuck
        // Clean valid samples recover upward even with bogus fec/snr absent.
        Sample bogus = clean(); bogus.fec_error = 1.0; bogus.fec_valid = false;
        bogus.margin_db = -5.2; bogus.margin_valid = false;
        for (int i = 0; i < 120; i++) l.tick(bogus, true, t += 100);
        CHECK(l.rung() == 0 && l.fast_score() == 0 && l.slow_score() < 5);
        // Link up restarts AUTO at R2; outage moves nothing.
        l.set_mode(Mode::Race, t);
        l.set_mode(Mode::Auto, t);
        t = run_clean(l, t + 100, 20200);
        CHECK(l.rung() == 0);
        for (int i = 0; i < 50; i++) l.tick(lossy(30, 30), false, t += 100);
        CHECK(l.rung() == 0);               // outage: hold
        auto e = l.link_up(t);
        CHECK(e.changed && l.rung() == 2);
    }
    // AUTO with score never arriving: R2 caps release to R1, not stuck.
    {
        Ladder l; l.set_mode(Mode::Auto, 0); Sample bad;
        for (uint64_t t = 100; t <= 6000; t += 100) l.tick(bad, true, t);
        CHECK(l.rung() == 1);
    }
    // Transient R2 want that clears inside the confirmation
    // window never steps; confirm count resets (run 34).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 20200);
        CHECK(l.rung() == 0);
        l.tick(lossy(15), true, t);
        l.tick(lossy(15), true, t + 100);
        CHECK(l.rung() == 0 && l.r2_confirm() == 2);
        t = run_clean(l, t + 200, 5100);    // inhibit served
        CHECK(l.rung() == 0 && l.r2_confirm() == 0);
        // Moderate loss still steps to R1 without confirmation.
        l.tick(lossy(3), true, t);
        l.tick(lossy(3), true, t + 100);
        CHECK(l.rung() == 1);
    }
    // R2b width gate (run 37): initial R2 clean never narrows.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 9900);
        CHECK(l.rung() == 2 && !l.width_capped());
        t = run_clean(l, t, 200);
        CHECK(l.rung() == 1 && !l.width_capped());
    }
    // Link formed into collapse: bad windows clear initial R2,
    // width only after 2.5 s sustained want==R2, releases on up-step.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        bool width_event = false;
        for (uint64_t t = 100; t <= 2400; t += 100) {
            auto e = l.tick(lossy(15), true, t);
            width_event |= e.width_changed;
        }
        CHECK(l.rung() == 2 && !l.width_capped() && !width_event);
        auto e = l.tick(lossy(15), true, 2600);
        CHECK(l.width_capped() && e.width_changed);
        // Recover: clean ticks, up-step after dwell releases width.
        uint64_t t = run_clean(l, 2700, 20000);
        CHECK(l.rung() <= 1 && !l.width_capped());
        (void)t;
    }
    // Confirmed R2 with brief bad (<2.5 s) then clean: no width.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 20200);
        CHECK(l.rung() == 0);
        t = run_clean(l, t, 5100);
        for (int i = 0; i < 10; i++) l.tick(lossy(15), true, t += 100);
        CHECK(l.rung() == 2 && !l.width_capped());
        t = run_clean(l, t + 100, 5000);
        CHECK(!l.width_capped());
    }
    // Stall-count up-gate (run 37): 1 stall in the fast window no
    // longer blocks R1->R0 (count 1 <= 1); 3 stalls in 1 s blocks
    // R2->R1 (count 3 > 2) until the ring clears.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);
        CHECK(l.rung() == 1);
        t = run_clean(l, t, 9900);          // dwell nearly served
        l.tick(lossy(0, 1), true, t += 100); // stall in window, dwell served
        CHECK(l.stall_rate() > 0 && l.stall_count_1s() == 1);
        l.tick(clean(), true, t += 100);
        CHECK(l.rung() == 0);               // old ==0 gate held this 200 ms
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 9400);
        for (int i = 0; i < 3; i++) l.tick(lossy(0, 1), true, t += 100);
        CHECK(l.stall_count_1s() == 3 && l.rung() == 2);
        t = run_clean(l, t + 100, 300);     // dwell served, count still 3
        CHECK(l.rung() == 2);               // blocked by stall count
        t = run_clean(l, t, 2000);          // ring clears, slow decays
        CHECK(l.rung() == 1);
    }
    // Dwell decay (run 37): failed up-step doubles to 20 s, 30 s
    // failure-free halves it back to the 10 s floor.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);
        CHECK(l.rung() == 1 && l.dwell_ms() == 10000);
        uint64_t fail_t = 0;
        for (uint64_t tt = t; tt <= t + 5100; tt += 100) {
            auto e = l.tick(lossy(15), true, tt);
            if (e.changed && e.to == 2) fail_t = tt;
        }
        CHECK(l.rung() == 2 && l.dwell_ms() == 20000 && fail_t);
        for (uint64_t tt = fail_t + 100; tt < fail_t + 29000; tt += 100)
            l.tick(lossy(5), true, tt);     // held bad: no up-step, no new fail
        CHECK(l.dwell_ms() == 20000);
        for (uint64_t tt = fail_t + 29000; tt <= fail_t + 32000; tt += 100)
            l.tick(lossy(5), true, tt);
        CHECK(l.dwell_ms() == 10000);       // decayed to floor
        for (uint64_t tt = fail_t + 30200; tt < fail_t + 70000; tt += 100)
            l.tick(lossy(5), true, tt);
        CHECK(l.dwell_ms() == 10000);       // floor holds
    }
    // Margin floor per-band sustain: 1.9 s at 1.5 dB then 0.4 dB
    // earns only the R1 floor at 2 s; R2 needs the <0.5 dB band's
    // own 2 s. Confirm + rung-change inhibit still apply.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 20200);
        t = run_clean(l, t, 5100);          // R0, inhibit served
        CHECK(l.rung() == 0 && l.margin_floor() == 0);
        const uint64_t s = t;
        for (uint64_t tt = s; tt < s + 1900; tt += 100)
            l.tick(with_margin(1.5), true, tt);
        l.tick(with_margin(0.4), true, s + 1900);  // R2 band starts
        CHECK(l.margin_floor() == 0 && l.rung() == 0);
        l.tick(with_margin(0.4), true, s + 2000);  // R1 band sustained
        CHECK(l.margin_floor() == 1 && l.rung() == 1);  // not instant R2
        for (uint64_t tt = s + 2100; tt < s + 3900; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 1 && l.rung() == 1);
        l.tick(with_margin(0.4), true, s + 3900);  // R2 band sustained
        CHECK(l.margin_floor() == 2 && l.rung() == 1);  // confirming/inhibited
        for (uint64_t tt = s + 4000; tt <= s + 7000; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.rung() == 2);               // inhibit lifted
    }
    // Margin recovery clears floor + timers: low margin must
    // re-sustain from scratch, and no stale floor blocks up-step.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 20200);
        t = run_clean(l, t, 5100);
        const uint64_t s = t;
        for (uint64_t tt = s; tt <= s + 2000; tt += 100)
            l.tick(with_margin(1.5), true, tt);
        CHECK(l.margin_floor() == 1 && l.rung() == 1);
        l.tick(with_margin(6.0), true, s + 2100);  // recovered
        CHECK(l.margin_floor() == 0 && l.rung() == 1);
        for (uint64_t tt = s + 2200; tt <= s + 4100; tt += 100)
            l.tick(with_margin(1.5), true, tt);
        CHECK(l.margin_floor() == 0);       // timer restarted
        l.tick(with_margin(1.5), true, s + 4200);
        CHECK(l.margin_floor() == 1);
        l.tick(with_margin(6.0), true, s + 4300);
        CHECK(l.margin_floor() == 0);
        // Down-step failed the R0 up-step (<15 s), so dwell
        // doubled: up-step at s+2000+20000.
        t = run_clean(l, s + 4400, 17700);
        CHECK(l.rung() == 0);               // up-step not floor-blocked
    }
    // Leaving the R2 band drops floor to R1 and clears the R2
    // timer; invalid margin clears floor + both timers (absent
    // evidence, not low margin), bogus margin never scores.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 20200);
        t = run_clean(l, t, 5100);
        const uint64_t s = t;
        for (uint64_t tt = s; tt <= s + 2200; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);  // confirm served
        l.tick(with_margin(1.5), true, s + 2300);
        CHECK(l.margin_floor() == 1 && l.rung() == 2);
        for (uint64_t tt = s + 2400; tt <= s + 4300; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 1);       // R2 timer restarted
        l.tick(with_margin(0.4), true, s + 4400);
        CHECK(l.margin_floor() == 2);
        Sample inv = clean(); inv.margin_db = -5; inv.margin_valid = false;
        l.tick(inv, true, s + 4500);
        CHECK(l.margin_floor() == 0 && l.rung() == 2 && l.fast_score() == 0);
        for (uint64_t tt = s + 4600; tt <= s + 6500; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 0);       // timers were cleared
        l.tick(with_margin(0.4), true, s + 6600);
        CHECK(l.margin_floor() == 2);
        Sample inv_only = margin_only(-5); inv_only.margin_valid = false;
        l.tick(inv_only, true, s + 6700);
        CHECK(l.margin_floor() == 0);
    }
    // Margin-only sample (valid=false, margin_valid=true) floors
    // and down-steps with score untouched; from link-up it also
    // holds R2 against the score-absent release.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 20200);
        t = run_clean(l, t, 5100);
        const uint64_t s = t;
        CHECK(l.rung() == 0 && l.fast_score() == 0 && l.slow_score() == 0);
        for (uint64_t tt = s; tt <= s + 1900; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 0 && l.rung() == 0);
        for (uint64_t tt = s + 2000; tt <= s + 2200; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);  // confirm served
        for (uint64_t tt = s + 2300; tt <= s + 8200; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2 && !l.width_capped());
        CHECK(l.fast_score() == 0 && l.slow_score() == 0);  // no corruption
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t tt = 100; tt <= 6100; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.rung() == 2 && l.margin_floor() == 2);  // no absent release
        CHECK(!l.width_capped());  // margin-only R2 never earns R2b
        CHECK(!l.score_valid() && l.fast_score() == 0 && l.slow_score() == 0);
        l.tick(margin_only(6.0), true, 6200);   // margin recovers
        CHECK(l.margin_floor() == 0);
        l.tick(margin_only(6.0), true, 6300);
        CHECK(l.rung() == 1);               // absent release now applies
    }
    // Mode/link reset clears floor + timers; no stale R2 floor
    // blocks the post-reset up-step.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 20200);
        t = run_clean(l, t, 5100);
        const uint64_t s = t;
        for (uint64_t tt = s; tt <= s + 2200; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);
        l.link_up(s + 2300);
        CHECK(l.rung() == 2 && l.margin_floor() == 0);
        for (uint64_t tt = s + 2400; tt <= s + 4300; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 0);       // timers restarted
        t = run_clean(l, s + 4400, 8000);   // dwell from link-up served
        CHECK(l.rung() == 1);               // up-step not floor-blocked
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t tt = 100; tt <= 2100; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);
        l.set_mode(Mode::Race, 2200);
        CHECK(l.margin_floor() == 0 && l.rung() == 0);
        l.set_mode(Mode::Auto, 2300);
        CHECK(l.margin_floor() == 0 && l.rung() == 2);
        for (uint64_t tt = 2400; tt <= 4300; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 0);       // timers restarted
    }
    // Actuation table is the design's R0-R2.
    CHECK(race::kRungs[0].share_permille == 500 && race::kRungs[0].retx_cap_frames == 2);
    CHECK(race::kRungs[1].share_permille == 420 && race::kRungs[1].focus_qp);
    CHECK(race::kRungs[2].share_permille == 360 && race::kRungs[2].mcs_cap == 6 &&
          race::kRungs[2].width_cap_mhz == 20 && race::kRungs[2].degraded_hold_s == 5);

    printf("race_mode: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
