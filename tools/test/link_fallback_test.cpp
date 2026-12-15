// Link Fallback score + ladder (radio/link_fallback.hpp): loss-first score,
// margin never down-steps alone, fast down / slow up with dwell and
// backoff, LOCK R0, score-absent holds/releases to R1, OFF is no
// rung. Run 107: AUTO starts R0 and down-steps on proof (initial
// inhibit exemption), short resend bursts at good margin are ignored.
// Run 109: every delivery down-step confirms in a leaky integrator
// (general 3 bad ticks, pure good-margin resend burst 8, clean ticks
// leak duty credit), echo ticks never complete a confirmation, R2
// stages unless stall/severe-loss/margin-floor driven, confirm
// credit expires after evidence gaps, R2b re-arms after a dip, and
// a short flap restarts at R1. Burst episodes are reported on the
// ending tick's Event.
#include "radio/link_fallback.hpp"

#include <cmath>
#include <cstring>
#include <cstdio>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

using link_fallback::Ladder;
using link_fallback::Mode;
using link_fallback::Sample;

// clean()/lossy() carry the default margin_db=99, margin_valid=true:
// the unknown-row sentinel, which must never read as good margin.
static Sample clean() { Sample s; s.valid = true; s.d_known = 30;
    s.margin_age_ms = 0; s.fec_age_ms = 0; return s; }
static Sample lossy(uint32_t resent, uint32_t stall = 0) {
    Sample s; s.valid = true; s.d_known = 30; s.d_resent = resent; s.d_stall = stall;
    s.margin_age_ms = 0; s.fec_age_ms = 0;
    return s;
}
static Sample with_margin(double m) { Sample s = clean(); s.margin_db = m; return s; }
static Sample lossy_margin(uint32_t resent, double m, uint32_t stall = 0) {
    Sample s = lossy(resent, stall); s.margin_db = m; return s;
}
static Sample custom(uint32_t known, uint32_t resent, uint32_t stall,
                     double margin, double fec = 0) {
    Sample s; s.valid = true; s.d_known = known; s.d_resent = resent;
    s.d_stall = stall; s.margin_db = margin; s.fec_error = fec;
    s.margin_age_ms = 0; s.fec_age_ms = 0; return s;
}
// Valid margin, no delivery sample (resend map absent).
static Sample margin_only(double m) { Sample s; s.margin_db = m; return s; }
// Stale tick: no fresh delivery, no valid margin - neither evidence.
static Sample stale() { Sample s; s.margin_valid = false; return s; }
// Tick clean samples for ms of simulated time from t; returns new t.
static uint64_t run_clean(Ladder& l, uint64_t t, uint64_t ms) {
    for (uint64_t end = t + ms; t < end; t += 100) l.tick(clean(), true, t);
    return t;
}

int main() {
    // Score math: clean is 0; margin alone caps at 10 (< R1's 15)
    // and its term is zero at the good-margin bar; FEC at normal
    // 5% barely corroborates; loss dominates.
    CHECK(link_fallback::score_window(0, 0, 0.0, 99) == 0);
    CHECK(link_fallback::score_window(0, 0, 0.0, -5) == 10.0);
    CHECK(link_fallback::kGoodMarginDb == 6.0);
    CHECK(link_fallback::score_window(0, 0, 0.0, link_fallback::kGoodMarginDb) == 0);
    CHECK(link_fallback::score_window(0, 0, 0.0, 5.99) > 0);
    CHECK(link_fallback::score_window(0, 0, 0.05, 99) < 3.0);
    CHECK(link_fallback::score_window(0.25, 0, 0.0, 99) == 55.0);
    CHECK(link_fallback::score_window(0, 0.05, 0.0, 99) == 35.0);
    CHECK(link_fallback::score_window(1, 1, 1, -5) == 100.0);
    // Margin table: MCS 8 down at 14.2 dB, MCS 0 at 2.6.
    CHECK(std::fabs(link_fallback::margin_db(20.0, 8) - 5.8) < 1e-9);
    CHECK(std::fabs(link_fallback::margin_db(2.6, 0)) < 1e-9);
    CHECK(link_fallback::margin_db(20.0, -2) > 90);

    // OFF: no rung, ticking changes nothing.
    {
        Ladder l;
        CHECK(l.rung() == -1);
        for (uint64_t t = 0; t < 5000; t += 100)
            CHECK(!l.tick(lossy(30, 30), true, t).changed);
        CHECK(l.rung() == -1);
    }
    // AUTO starts R0 max quality (run 107), clean stays R0; link-up
    // restarts R0 (changed only from another rung, width released);
    // OFF internal rung reads -1 and link-up there changes nothing.
    {
        Ladder l;
        auto e = l.set_mode(Mode::Auto, 0);
        CHECK(e.changed && e.from == -1 && e.to == 0 && l.rung() == 0);
        uint64_t t = run_clean(l, 100, 20000);
        CHECK(l.rung() == 0 && !l.width_capped() && l.confirm_x10() == 0);
        // Drive to R2b, then link-up back to R0.
        l.tick(lossy(15), true, t);
        l.tick(lossy(15), true, t + 100);
        l.tick(lossy(15), true, t + 200);
        CHECK(l.rung() == 2);
        for (uint64_t tt = t + 300; tt <= t + 2700; tt += 100)
            l.tick(lossy(15), true, tt);
        CHECK(l.width_capped());            // entry t+200, width +2500
        e = l.link_up(t + 2800);
        CHECK(e.changed && e.from == 2 && e.to == 0 && e.width_changed);
        CHECK(l.rung() == 0 && !l.width_capped());
        t = run_clean(l, t + 2900, 5000);
        CHECK(l.rung() == 0);
        e = l.link_up(t);                   // already R0: no change event
        CHECK(!e.changed && !e.width_changed && l.rung() == 0);
        l.set_mode(Mode::LockR0, t + 100);
        CHECK(l.rung() == 0);
        e = l.set_mode(Mode::Auto, t + 200);
        CHECK(e.changed && l.rung() == 0);
        l.set_mode(Mode::Off, t + 300);
        CHECK(l.rung() == -1);
        e = l.link_up(t + 400);
        CHECK(!e.changed && l.rung() == -1);
        l.set_mode(Mode::Auto, t + 500);
        CHECK(l.rung() == 0);
    }
    // Weak start, non-burst collapse (run 107): R2 at +300 despite
    // the set-mode inhibit (initial exemption), then walks up one
    // rung per dwell on clean proof; a later fade confirms over
    // 3 windows before skipping R1 (run 34).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        auto e = l.tick(lossy(15), true, 100);
        CHECK(!e.changed && l.rung() == 0 && l.r2_confirm_x10() == 10 &&
              l.confirm_x10() == 10);
        e = l.tick(lossy(15), true, 200);
        CHECK(!e.changed && l.rung() == 0 && l.r2_confirm_x10() == 20);
        e = l.tick(lossy(15), true, 300);
        CHECK(e.changed && l.rung() == 2);  // R2 @ +300, not +5100
        uint64_t t = run_clean(l, 400, 9900);
        CHECK(l.rung() == 2);               // dwell not yet served
        t = run_clean(l, t, 200);
        CHECK(l.rung() == 1);               // one rung up at +10300
        t = run_clean(l, t, 9800);
        CHECK(l.rung() == 1);               // next dwell
        t = run_clean(l, t, 200);
        CHECK(l.rung() == 0);
        t = run_clean(l, t, 5100);          // rung-change inhibit served
        e = l.tick(lossy(15), true, t);
        CHECK(!e.changed && l.rung() == 0 && l.r2_confirm_x10() == 10);
        e = l.tick(lossy(15), true, t + 100);
        CHECK(!e.changed && l.rung() == 0 && l.r2_confirm_x10() == 20);
        e = l.tick(lossy(15), true, t + 200);
        CHECK(e.changed && l.rung() == 2);
    }
    // Gradual fade inside the initial window (run 107/109): R1
    // confirms over 3 bad ticks at +300, want R2 from +400, R2 at
    // +600 - the inhibit from the R1 step must not strand the
    // descent at R1 until +5100.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy(3), true, 100);        // 10% resent: score 22
        CHECK(l.rung() == 0 && l.confirm_x10() == 10);
        l.tick(lossy(3), true, 200);
        CHECK(l.rung() == 0 && l.confirm_x10() == 20);
        l.tick(lossy(3), true, 300);
        CHECK(l.rung() == 1);               // R1 @ +300, confirmed
        l.tick(lossy(15), true, 400);       // want R2 from +400
        CHECK(l.rung() == 1 && l.r2_confirm_x10() == 10);
        l.tick(lossy(15), true, 500);
        CHECK(l.rung() == 1 && l.r2_confirm_x10() == 20);
        l.tick(lossy(15), true, 600);
        CHECK(l.rung() == 2);               // R2 @ +600, exempt
    }
    // Stall rate alone forces R2; moderate loss only R1. After the
    // initial window the rung-change inhibit applies in full:
    // confirmation completes inside it, step lands when it lifts.
    {
        Ladder l;
        l.set_mode(Mode::LockR0, 0);
        CHECK(l.rung() == 0);
        // LOCK R0: even collapse does not move it, score still reads.
        for (uint64_t t = 100; t < 2000; t += 100) l.tick(lossy(30, 30), true, t);
        CHECK(l.rung() == 0 && l.fast_score() >= 90);
        l.set_mode(Mode::Auto, 2000);
        CHECK(l.rung() == 0);
        uint64_t t = run_clean(l, 2100, 10100);  // initial window served
        CHECK(l.rung() == 0);
        // 3 resent / 30 known = 10%: score 22 -> R1, not R2. First
        // tick's window is half clean (score 11, no want); R1 then
        // confirms over 3 bad ticks (run 109).
        l.tick(lossy(3), true, t);
        CHECK(l.rung() == 0 && l.confirm_x10() == 0);
        l.tick(lossy(3), true, t + 100);
        l.tick(lossy(3), true, t + 200);
        CHECK(l.rung() == 0 && l.confirm_x10() == 20);
        l.tick(lossy(3), true, t + 300);
        CHECK(l.rung() == 1);
        // 1 stall / 30 = 3.3% > 2%: R2 after 3 confirming bad ticks;
        // R1 holds while confirming and while inhibited.
        l.tick(lossy(0, 1), true, t + 400);  // window stall 1/60, want R1
        CHECK(l.rung() == 1 && l.r2_confirm_x10() == 0);
        l.tick(lossy(0, 1), true, t + 500);
        l.tick(lossy(0, 1), true, t + 600);
        CHECK(l.rung() == 1 && l.r2_confirm_x10() == 20);
        for (uint64_t tt = t + 700; tt < t + 5300; tt += 100)
            l.tick(lossy(0, 1), true, tt);
        CHECK(l.rung() == 1);               // confirmed but inhibited
        l.tick(lossy(0, 1), true, t + 5300);
        CHECK(l.rung() == 2);               // inhibit lifted, sustained fade steps
    }
    // Failed up-step doubles the dwell. The failing down-step is
    // delayed by confirmation + inhibit (initial window over),
    // sustained loss still lands it.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy(15), true, 100);
        l.tick(lossy(15), true, 200);
        l.tick(lossy(15), true, 300);
        CHECK(l.rung() == 2);
        uint64_t t = run_clean(l, 400, 10100);
        CHECK(l.rung() == 1);               // up at 10300
        for (uint64_t tt = t; tt < t + 4800; tt += 100)
            l.tick(lossy(15), true, tt);
        CHECK(l.rung() == 1);               // inhibited until 15300
        l.tick(lossy(15), true, t + 4800);
        CHECK(l.rung() == 2 && l.dwell_ms() == 20000);
        t = run_clean(l, t + 4900, 19900);
        CHECK(l.rung() == 2);               // doubled dwell (20 s)
        t = run_clean(l, t, 200);
        CHECK(l.rung() == 1);
    }
    // Score absent while linked: hold briefly, then toward R1;
    // outage holds; link-up restarts R0 with no change event.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 2000);
        CHECK(l.rung() == 0);
        Sample bad;  // invalid delivery: absent != bad
        for (int i = 0; i < 5; i++) l.tick(bad, true, t += 100);
        CHECK(l.rung() == 0);               // grace: hold
        for (int i = 0; i < 44; i++) l.tick(bad, true, t += 100);
        CHECK(l.rung() == 0);               // release not yet due
        l.tick(bad, true, t += 100);
        CHECK(l.rung() == 1);               // persistent: toward R1, never blind R0
        // Clean valid samples recover upward even with bogus fec/snr absent.
        Sample bogus = clean(); bogus.fec_error = 1.0; bogus.fec_valid = false;
        bogus.margin_db = -5.2; bogus.margin_valid = false;
        for (int i = 0; i < 99; i++) l.tick(bogus, true, t += 100);
        CHECK(l.rung() == 1);               // dwell not yet served
        l.tick(bogus, true, t += 100);
        CHECK(l.rung() == 0 && l.fast_score() == 0 && l.slow_score() < 5);
        l.set_mode(Mode::LockR0, t);
        l.set_mode(Mode::Auto, t);
        t = run_clean(l, t + 100, 2000);
        CHECK(l.rung() == 0);
        for (int i = 0; i < 50; i++) l.tick(lossy(30, 30), false, t += 100);
        CHECK(l.rung() == 0);               // outage: hold
        auto e = l.link_up(t);
        CHECK(!e.changed && l.rung() == 0);
    }
    // AUTO with score never arriving: blind R0 releases to R1 at
    // ~+5100 (run 107), not stuck at max quality.
    {
        Ladder l; l.set_mode(Mode::Auto, 0); Sample bad;
        for (uint64_t t = 100; t <= 5000; t += 100) l.tick(bad, true, t);
        CHECK(l.rung() == 0);
        l.tick(bad, true, 5100);
        CHECK(l.rung() == 1);
    }
    // Score absent from R2 releases to R1 (caps off), never R0.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy(15), true, 100);
        l.tick(lossy(15), true, 200);
        l.tick(lossy(15), true, 300);
        CHECK(l.rung() == 2);
        Sample bad;
        for (uint64_t t = 400; t <= 5300; t += 100) l.tick(bad, true, t);
        CHECK(l.rung() == 2 && !l.width_capped());
        l.tick(bad, true, 5400);
        CHECK(l.rung() == 1);
    }
    // run109_echo_tick_cannot_complete_confirm: transient R2 want
    // that clears inside confirmation never steps, and the echo
    // tick leaks credit instead of completing it.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);  // initial window served
        for (int i = 0; i < 4; i++) l.tick(lossy(3), true, t + i * 100);
        CHECK(l.rung() == 1);               // R1 confirmed, inhibit starts
        t = run_clean(l, t + 400, 10100);
        CHECK(l.rung() == 0);               // recovered, inhibit running
        l.tick(lossy(15), true, t);
        l.tick(lossy(15), true, t + 100);
        CHECK(l.rung() == 0 && l.r2_confirm_x10() == 20);
        l.tick(clean(), true, t + 200);     // echo: want R2, current clean
        CHECK(l.rung() == 0 && l.r2_confirm_x10() == 19);
        l.tick(clean(), true, t + 300);
        CHECK(l.rung() == 0 && l.r2_confirm_x10() == 18);
        t = run_clean(l, t + 400, 5100);    // inhibit + credit decay served
        CHECK(l.confirm_x10() == 0);
        // Moderate loss steps to R1 only after 3 bad ticks.
        l.tick(lossy(3), true, t);          // diluted window, no want
        l.tick(lossy(3), true, t + 100);
        l.tick(lossy(3), true, t + 200);
        CHECK(l.rung() == 0);
        l.tick(lossy(3), true, t + 300);
        CHECK(l.rung() == 1);
    }
    // R2b width gate (run 37/107): width at R2 entry + 2.5 s of
    // sustained delivery want==R2, never from the start alone;
    // releases on the up-step out of R2.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        bool width_event = false;
        for (uint64_t t = 100; t <= 2700; t += 100) {
            auto e = l.tick(lossy(15), true, t);
            width_event |= e.width_changed;
        }
        CHECK(l.rung() == 2 && !l.width_capped() && !width_event);
        auto e = l.tick(lossy(15), true, 2800);  // entry 300 + 2500
        CHECK(l.width_capped() && e.width_changed);
        uint64_t t = run_clean(l, 2900, 20000);
        CHECK(l.rung() == 0 && !l.width_capped());
        (void)t;
    }
    // Weak start, burst-classified collapse (run 109): severe
    // resend at good margin confirms over 8 bad ticks, R2 at +800,
    // width at entry + 2500 = +3300; episode ends not ignored.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 700; t += 100) {
            auto e = l.tick(lossy_margin(15, 10.0), true, t);
            CHECK(!e.changed && !e.burst_ended && l.rung() == 0);
        }
        CHECK(l.confirm_x10() == 70 && l.r2_confirm_x10() == 70);
        auto e = l.tick(lossy_margin(15, 10.0), true, 800);
        CHECK(e.changed && l.rung() == 2);  // 8th bad tick steps
        CHECK(e.burst_ended && !e.burst_ignored && e.burst_ticks == 8);
        CHECK(e.burst_peak_resent_rate == 0.5 && e.burst_peak_want == 2);
        CHECK(e.burst_peak_confirm_x10 == 80);
        CHECK(e.burst_min_margin_db == 10.0 && !e.burst_inhibited);
        for (uint64_t t = 900; t <= 3200; t += 100)
            l.tick(lossy_margin(15, 10.0), true, t);
        CHECK(!l.width_capped());
        l.tick(lossy_margin(15, 10.0), true, 3300);
        CHECK(l.width_capped());
    }
    // Confirmed R2 with brief bad (<2.5 s) then clean: no width.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 5000);
        for (int i = 0; i < 10; i++) l.tick(lossy(15), true, t += 100);
        CHECK(l.rung() == 2 && !l.width_capped());
        t = run_clean(l, t + 100, 5000);
        CHECK(!l.width_capped());
    }
    // run109_r2b_rearm_after_dip: one dip resets the width clock,
    // sustained bad re-arms it; width lands 2.5 s after the dip
    // instead of being forfeited for the whole R2 stay (audit C16).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 900; t += 100)
            l.tick(lossy(15), true, t);
        CHECK(l.rung() == 2 && !l.width_capped());
        l.tick(clean(), true, 1000);        // echo, still want R2
        l.tick(clean(), true, 1100);        // want 0: clock reset
        for (uint64_t t = 1200; t <= 3600; t += 100)
            l.tick(lossy(15), true, t);
        CHECK(l.rung() == 2 && !l.width_capped());
        l.tick(lossy(15), true, 3700);      // re-armed 1200 + 2500
        CHECK(l.width_capped());
    }
    // Stall-count up-gate (run 37): 1 stall in the fast window no
    // longer blocks R1->R0 (count 1 <= 1); 3 stalls in 1 s blocks
    // R2->R1 (count 3 > 2) until the ring clears.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100) l.tick(lossy(3), true, t);
        CHECK(l.rung() == 1);               // R1 confirmed at +300
        uint64_t t = run_clean(l, 400, 9900);  // dwell served at +10300
        l.tick(lossy(0, 1), true, t);       // stall in window, dwell served
        CHECK(l.stall_rate() > 0 && l.stall_count_1s() == 1);
        CHECK(l.rung() == 0);               // old ==0 gate held this 200 ms
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy(15), true, 100);
        l.tick(lossy(15), true, 200);
        l.tick(lossy(15), true, 300);
        CHECK(l.rung() == 2);
        uint64_t t = run_clean(l, 400, 9000);
        for (int i = 0; i < 3; i++) l.tick(lossy(0, 1), true, t += 100);
        CHECK(l.stall_count_1s() == 3 && l.rung() == 2);
        t = run_clean(l, t + 100, 700);     // dwell served, count still 3
        CHECK(l.rung() == 2);               // blocked by stall count
        t = run_clean(l, t, 2000);          // ring clears, slow decays
        CHECK(l.rung() == 1);
    }
    // Dwell decay (run 37): failed up-step doubles to 20 s, 30 s
    // failure-free halves it back to the 10 s floor.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy(15), true, 100);
        l.tick(lossy(15), true, 200);
        l.tick(lossy(15), true, 300);
        uint64_t t = run_clean(l, 400, 10100);
        CHECK(l.rung() == 1 && l.dwell_ms() == 10000);
        uint64_t fail_t = 0;
        for (uint64_t tt = t; tt <= t + 4800; tt += 100) {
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
        for (uint64_t tt = fail_t + 32100; tt < fail_t + 50000; tt += 100)
            l.tick(lossy(5), true, tt);
        CHECK(l.dwell_ms() == 10000);       // floor holds
    }
    // Margin floor per-band sustain: 1.9 s at 1.5 dB then 0.4 dB
    // earns only the R1 floor at 2 s; R2 needs the <0.5 dB band's
    // own 2 s. Confirm + rung-change inhibit still apply (initial
    // window served in the setup).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);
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
        for (uint64_t tt = s + 4000; tt < s + 7000; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.rung() == 1);
        l.tick(with_margin(0.4), true, s + 7000);
        CHECK(l.rung() == 2);               // inhibit lifted
    }
    // Margin floor inside the initial window (run 107): the
    // floor down-step is inhibit-exempt like a score down-step.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 2000; t += 100)
            l.tick(margin_only(1.5), true, t);
        CHECK(l.margin_floor() == 0 && l.rung() == 0);
        l.tick(margin_only(1.5), true, 2100);
        CHECK(l.margin_floor() == 1 && l.rung() == 1);  // exempt, not +5100
    }
    // Margin recovery clears floor + timers: low margin must
    // re-sustain from scratch, and no stale floor blocks up-step.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);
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
        t = run_clean(l, s + 4400, 7600);
        CHECK(l.rung() == 1);               // dwell not yet served
        t = run_clean(l, t, 200);
        CHECK(l.rung() == 0);               // up-step not floor-blocked
    }
    // Leaving the R2 band drops floor to R1 and clears the R2
    // timer; invalid margin clears floor + both timers (absent
    // evidence, not low margin), bogus margin never scores.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);
        const uint64_t s = t;
        for (uint64_t tt = s; tt <= s + 2200; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);  // floor sustain served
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
    // and down-steps with score untouched; the floor's 2 s sustain
    // is its confirmation and margin-only ticks earn no delivery
    // confirm credit (run 109).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);
        const uint64_t s = t;
        CHECK(l.rung() == 0 && l.fast_score() == 0 && l.slow_score() == 0);
        for (uint64_t tt = s; tt <= s + 1900; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 0 && l.rung() == 0 && l.confirm_x10() == 0);
        l.tick(margin_only(0.4), true, s + 2000);
        CHECK(l.margin_floor() == 2 && l.rung() == 2 &&
              l.r2_confirm_x10() == 0 && l.confirm_x10() == 0);
        l.tick(margin_only(0.4), true, s + 2100);
        CHECK(l.rung() == 2);
        l.tick(margin_only(0.4), true, s + 2200);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);  // sustain served
        for (uint64_t tt = s + 2300; tt <= s + 8200; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2 && !l.width_capped());
        CHECK(l.fast_score() == 0 && l.slow_score() == 0);  // no corruption
    }
    // Margin-only floor from the R0 start (run 107): exempt
    // descent to R2, floor holds it against the absent release,
    // and the release after margin recovery is never exempt -
    // it waits out the inhibit from the R2 step.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t tt = 100; tt <= 6100; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.rung() == 2 && l.margin_floor() == 2);  // no absent release
        CHECK(!l.width_capped());  // margin-only R2 never earns R2b
        CHECK(!l.score_valid() && l.fast_score() == 0 && l.slow_score() == 0);
        l.tick(margin_only(6.0), true, 6200);   // margin recovers
        CHECK(l.margin_floor() == 0 && l.rung() == 2);
        for (uint64_t tt = 6300; tt <= 7000; tt += 100)
            l.tick(margin_only(6.0), true, tt);
        CHECK(l.rung() == 2);               // release inhibited, not exempt
        l.tick(margin_only(6.0), true, 7100);
        CHECK(l.rung() == 1);               // absent release now applies
    }
    // Mode/link reset clears floor + timers; no stale floor
    // blocks the post-reset up-step.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);
        const uint64_t s = t;
        for (uint64_t tt = s; tt <= s + 2200; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);
        auto e = l.link_up(s + 2300);
        CHECK(e.changed && l.rung() == 0 && l.margin_floor() == 0);
        for (uint64_t tt = s + 2400; tt <= s + 4300; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 0 && l.rung() == 0);  // timers restarted
        l.tick(with_margin(6.0), true, s + 4400);
        for (uint64_t tt = s + 4500; tt <= s + 4800; tt += 100)
            l.tick(lossy(3), true, tt);     // diluted + 3 bad ticks
        CHECK(l.rung() == 1);
        t = run_clean(l, s + 4900, 9700);
        CHECK(l.rung() == 1);
        t = run_clean(l, t, 300);
        CHECK(l.rung() == 0);               // up-step not floor-blocked
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t tt = 100; tt <= 2300; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);
        l.set_mode(Mode::LockR0, 2400);
        CHECK(l.margin_floor() == 0 && l.rung() == 0);
        l.set_mode(Mode::Auto, 2500);
        CHECK(l.margin_floor() == 0 && l.rung() == 0);
        for (uint64_t tt = 2600; tt <= 4500; tt += 100)
            l.tick(margin_only(0.4), true, tt);
        CHECK(l.margin_floor() == 0);       // timers restarted
        l.tick(margin_only(0.4), true, 4600);
        CHECK(l.margin_floor() == 2 && l.rung() == 2);  // sustain served
    }
    // Burst ignored, 1-sample at good margin (run 109): one bad
    // tick of credit, the echo leaks instead of adding, episode
    // ends ignored when credit decays to zero. Slow EWMA is
    // unchanged by the burst gate (poisoning bounded as before).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        auto e = l.tick(lossy_margin(15, 10.0), true, 100);
        CHECK(!e.changed && !e.burst_ended && l.rung() == 0 &&
              l.confirm_x10() == 10 && l.slow_score() == 55.0);
        e = l.tick(with_margin(10.0), true, 200);  // echo: leaks
        CHECK(!e.changed && !e.burst_ended && l.rung() == 0 &&
              l.confirm_x10() == 9);
        e = l.tick(with_margin(10.0), true, 300);
        CHECK(!e.burst_ended && l.confirm_x10() == 8);
        CHECK(std::fabs(l.slow_score() - 53.23) < 0.01);  // EWMA unchanged
        for (uint64_t t = 400; t <= 1100; t += 100)
            e = l.tick(with_margin(10.0), true, t);
        CHECK(e.burst_ended && e.burst_ignored && e.burst_ticks == 1);
        CHECK(e.burst_peak_resent_rate == 0.5 && e.burst_peak_stall_rate == 0);
        CHECK(e.burst_min_margin_db == 10.0 && e.burst_peak_want == 2);
        CHECK(e.burst_peak_confirm_x10 == 10);
        CHECK(!e.burst_inhibited && l.rung() == 0 && l.confirm_x10() == 0);
        uint64_t t = run_clean(l, 1200, 6000);
        CHECK(l.rung() == 0);               // no later step
        (void)t;
    }
    // Burst ignored, 2-sample at good margin (run 109): 2 bad
    // ticks of credit, echo leaks, episode ignored on decay.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy_margin(15, 10.0), true, 100);
        l.tick(lossy_margin(15, 10.0), true, 200);
        auto e = l.tick(with_margin(10.0), true, 300);  // echo: leaks
        CHECK(!e.changed && !e.burst_ended && l.rung() == 0 &&
              l.confirm_x10() == 19);
        for (uint64_t t = 400; t <= 2200; t += 100)
            e = l.tick(with_margin(10.0), true, t);
        CHECK(e.burst_ended && e.burst_ignored && e.burst_ticks == 2);
        CHECK(e.burst_peak_confirm_x10 == 20);
        CHECK(l.rung() == 0);
        uint64_t t = run_clean(l, 2300, 6000);
        CHECK(l.rung() == 0);
        (void)t;
    }
    // Burst ignored, 1-sample want-R1 (run 109): one bad tick,
    // credit decays, episode ignored.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        auto e = l.tick(lossy_margin(3, 10.0), true, 100);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 10);
        for (uint64_t t = 200; t <= 1100; t += 100)
            e = l.tick(with_margin(10.0), true, t);
        CHECK(e.burst_ended && e.burst_ignored && e.burst_ticks == 1);
        CHECK(e.burst_peak_want == 1 && e.burst_peak_resent_rate == 0.1);
        CHECK(l.rung() == 0);
    }
    // Sustained resend at good margin (run 109): held through
    // the 7th bad tick, steps R1 on the 8th, episode not ignored.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 700; t += 100) {
            auto e = l.tick(lossy_margin(3, 10.0), true, t);
            CHECK(!e.changed && !e.burst_ended && l.rung() == 0);
        }
        CHECK(l.confirm_x10() == 70);
        auto e = l.tick(lossy_margin(3, 10.0), true, 800);
        CHECK(e.changed && l.rung() == 1 && l.confirm_x10() == 80);
        CHECK(e.burst_ended && !e.burst_ignored && e.burst_ticks == 8);
        CHECK(e.burst_peak_want == 1 && e.burst_peak_confirm_x10 == 80);
    }
    // run109_r1_confirm_all_classes: poor-margin resend confirms
    // over 3 bad ticks instead of stepping on the first want tick.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        auto e = l.tick(lossy_margin(3, 3.0), true, 100);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 10);
        e = l.tick(lossy_margin(3, 3.0), true, 200);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 20);
        e = l.tick(lossy_margin(3, 3.0), true, 300);
        CHECK(e.changed && l.rung() == 1 && !e.burst_ended);
    }
    // Stall burst: stall >2% forces R2 on the 3-tick confirm even
    // at good margin (stall safety path stays timely, run 109).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy_margin(0, 10.0, 1), true, 100);
        CHECK(l.rung() == 0 && l.r2_confirm_x10() == 10);
        l.tick(lossy_margin(0, 10.0, 1), true, 200);
        CHECK(l.rung() == 0 && l.r2_confirm_x10() == 20);
        auto e = l.tick(lossy_margin(0, 10.0, 1), true, 300);
        CHECK(e.changed && l.rung() == 2 && !e.burst_ended);
    }
    // Stall 1.9% + trivial resent (run 109): want R1, loss term
    // alone under threshold, general class confirms over 3 ticks.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        auto e = l.tick(custom(1000, 10, 19, 10.0), true, 100);
        CHECK(!e.changed && l.rung() == 0);
        l.tick(custom(1000, 10, 19, 10.0), true, 200);
        e = l.tick(custom(1000, 10, 19, 10.0), true, 300);
        CHECK(e.changed && l.rung() == 1 && !e.burst_ended);
    }
    // FEC-driven want (run 109): loss term under the R1 threshold,
    // FEC corroboration crosses it, general 3-tick confirm.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        auto e = l.tick(custom(1000, 64, 0, 10.0, 0.05), true, 100);
        CHECK(!e.changed && l.rung() == 0);
        l.tick(custom(1000, 64, 0, 10.0, 0.05), true, 200);
        e = l.tick(custom(1000, 64, 0, 10.0, 0.05), true, 300);
        CHECK(e.changed && l.rung() == 1 && !e.burst_ended);
    }
    // Good-margin boundary (run 109): 6.0 dB is burst class (8
    // ticks), 5.99 / sentinel / invalid are general class (3
    // ticks) - unknown margin is never an instant bypass.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        auto e = l.tick(lossy_margin(3, 6.0), true, 100);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 10);
        for (uint64_t t = 200; t <= 700; t += 100)
            l.tick(lossy_margin(3, 6.0), true, t);
        CHECK(l.rung() == 0);               // burst hold still running
        e = l.tick(lossy_margin(3, 6.0), true, 800);
        CHECK(e.changed && l.rung() == 1);
    }
    for (double m : {5.99, 99.0}) {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        auto e = l.tick(lossy_margin(3, m), true, 100);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 10);
        l.tick(lossy_margin(3, m), true, 200);
        e = l.tick(lossy_margin(3, m), true, 300);
        CHECK(e.changed && l.rung() == 1 && !e.burst_ended);
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        Sample s = lossy_margin(3, 99.0); s.margin_valid = false;
        auto e = l.tick(s, true, 100);      // invalid sentinel
        CHECK(!e.changed && l.rung() == 0);
        l.tick(s, true, 200);
        e = l.tick(s, true, 300);
        CHECK(e.changed && l.rung() == 1 && !e.burst_ended);
    }
    // Margin transition mid-confirm, good -> poor (run 109):
    // class credit is separate - burst credit cannot spend at the
    // general threshold, the poor ticks confirm on their own.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy_margin(15, 10.0), true, 100);
        l.tick(lossy_margin(15, 10.0), true, 200);
        CHECK(l.rung() == 0 && l.confirm_x10() == 20);
        auto e = l.tick(lossy_margin(15, 3.0), true, 300);
        CHECK(!e.changed && l.rung() == 0);  // one poor tick: no spend
        l.tick(lossy_margin(15, 3.0), true, 400);
        CHECK(l.rung() == 0);
        e = l.tick(lossy_margin(15, 3.0), true, 500);
        CHECK(e.changed && l.rung() == 2);   // 3rd general bad tick
        CHECK(e.burst_ended && !e.burst_ignored && e.burst_ticks == 2);
        CHECK(e.burst_min_margin_db == 10.0);
    }
    // Margin transition mid-confirm, poor -> good (run 109):
    // general credit cannot spend at the burst threshold either;
    // the good ticks confirm over their own 8.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy(15), true, 100);       // sentinel margin: general
        l.tick(lossy(15), true, 200);
        CHECK(l.rung() == 0 && l.confirm_x10() == 20 &&
              l.r2_confirm_x10() == 20);
        for (uint64_t t = 300; t <= 900; t += 100) {
            auto e = l.tick(lossy_margin(15, 10.0), true, t);
            CHECK(!e.changed && l.rung() == 0);
        }
        auto e = l.tick(lossy_margin(15, 10.0), true, 1000);
        CHECK(e.changed && l.rung() == 2);
        CHECK(e.burst_ended && !e.burst_ignored && e.burst_ticks == 8);
        CHECK(e.burst_peak_confirm_x10 == 80);
    }
    // run109_class_flip_cannot_spend_burst_credit: margin jitter
    // across the 6 dB bar, and a single stale-margin tick, cannot
    // complete a burst confirmation at the general threshold.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100)
            l.tick(lossy_margin(3, 10.0), true, t);
        CHECK(l.rung() == 0 && l.confirm_x10() == 30);
        auto e = l.tick(lossy_margin(3, 5.99), true, 400);
        CHECK(!e.changed && l.rung() == 0);
        Sample stale_m = lossy_margin(3, 10.0);
        stale_m.margin_age_ms = link_fallback::kMarginFreshMs + 1;
        e = l.tick(stale_m, true, 500);
        CHECK(!e.changed && l.rung() == 0);
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 500; t += 100) {
            auto e = l.tick(lossy_margin(3, (t / 100) % 2 ? 6.1 : 5.9),
                            true, t);
            CHECK(!e.changed && l.rung() == 0);  // jitter: no fast step
        }
        auto e = l.tick(lossy_margin(3, 5.9), true, 600);
        CHECK(e.changed && l.rung() == 1);  // 3rd general-class tick
    }
    // run109_confirm_expires_after_gap: stale ticks neither
    // complete nor leak credit inside the gap bound, and credit
    // expires once the evidence gap exceeds it.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100)
            l.tick(lossy_margin(15, 10.0), true, t);
        CHECK(l.rung() == 0 && l.confirm_x10() == 30);
        auto e = l.tick(stale(), true, 400);
        CHECK(!e.changed && !e.burst_ended && l.confirm_x10() == 30);
        e = l.tick(stale(), true, 500);
        CHECK(!e.changed && !e.burst_ended && l.confirm_x10() == 30);
        e = l.tick(lossy_margin(15, 10.0), true, 600);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 40);
        for (uint64_t t = 700; t <= 900; t += 100)
            l.tick(lossy_margin(15, 10.0), true, t);
        e = l.tick(lossy_margin(15, 10.0), true, 1000);
        CHECK(e.changed && l.rung() == 2 && l.confirm_x10() == 80);
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100)
            l.tick(lossy_margin(15, 10.0), true, t);
        for (uint64_t t = 400; t <= 5300; t += 100) {
            auto e = l.tick(stale(), true, t);
            CHECK(!e.burst_ended && l.rung() == 0);
        }
        auto e = l.tick(stale(), true, 5400);  // absence > 5 s: expired
        CHECK(e.burst_ended && !e.burst_ignored && e.burst_ticks == 3);
        CHECK(l.confirm_x10() == 0 && l.r2_confirm_x10() == 0);
        e = l.tick(lossy_margin(15, 10.0), true, 5500);
        CHECK(!e.changed && l.confirm_x10() == 10);
    }
    // Stale gap mid-burst (run 109): short gap keeps credit, the
    // burst still ends ignored when credit decays.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy_margin(15, 10.0), true, 100);
        auto e = l.tick(stale(), true, 200);
        CHECK(!e.burst_ended && l.confirm_x10() == 10 && l.rung() == 0);
        l.tick(lossy_margin(15, 10.0), true, 300);
        CHECK(l.confirm_x10() == 20);
        l.tick(with_margin(10.0), true, 400);  // echo leaks
        CHECK(l.confirm_x10() == 19);
        for (uint64_t t = 500; t <= 2300; t += 100)
            e = l.tick(with_margin(10.0), true, t);
        CHECK(e.burst_ended && e.burst_ignored && e.burst_ticks == 2);
        CHECK(l.rung() == 0);
    }
    // run109_margin_only_cannot_complete_confirm: margin-valid
    // ticks without delivery neither add nor leak credit.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100)
            l.tick(lossy_margin(15, 10.0), true, t);
        auto e = l.tick(margin_only(10.0), true, 400);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 30);
        e = l.tick(margin_only(10.0), true, 500);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 30);
        e = l.tick(lossy_margin(15, 10.0), true, 600);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 40);
    }
    // Episode ends on score-absent (run 107/109): delivery stops
    // mid-burst, stale ticks hold it until the expiry bound, then
    // it ends not counted as the absent release fires.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy_margin(15, 10.0), true, 100);
        l.tick(lossy_margin(15, 10.0), true, 200);
        for (uint64_t t = 300; t <= 5200; t += 100) {
            auto e = l.tick(stale(), true, t);
            CHECK(!e.burst_ended && l.rung() == 0);
        }
        auto e = l.tick(stale(), true, 5300);  // absence > 5 s
        CHECK(e.burst_ended && !e.burst_ignored && e.burst_ticks == 2);
        CHECK(l.rung() == 1);               // absent release to R1
    }
    // run109_sparse_delivery_intermediate_ticks: severe samples
    // seconds apart with the caller's 100 ms zero-known/stale
    // ticks between still accumulate duty and step - those ticks
    // carry no clean frames.
    for (int variant = 0; variant < 2; variant++) {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        Sample zero = clean(); zero.d_known = 0;
        for (int i = 0; i < 2; i++) {
            const uint64_t t = 100 + i * 2000;
            l.tick(custom(100, 25, 0, 3.0), true, t);
            for (uint64_t tt = t + 100; tt < t + 2000; tt += 100)
                l.tick(variant ? stale() : zero, true, tt);
            CHECK(l.rung() == 0);
        }
        auto e = l.tick(custom(100, 25, 0, 3.0), true, 4100);
        CHECK(e.changed && l.rung() == 2);   // 3rd severe sample
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        Sample zero = clean(); zero.d_known = 0;
        Ladder::Event e;
        for (int i = 0; i < 8; i++) {
            const uint64_t t = 100 + i * 2000;
            e = l.tick(lossy_margin(15, 10.0), true, t);
            if (i < 7) {
                CHECK(!e.changed && l.rung() == 0);
                for (uint64_t tt = t + 100; tt < t + 2000; tt += 100)
                    l.tick(zero, true, tt);
            }
        }
        CHECK(e.changed && l.rung() == 2);   // 8th burst sample
        CHECK(e.burst_ended && !e.burst_ignored && e.burst_ticks == 8);
    }
    {
        // Tiny sparse evidence: 5 known all resent every 1100 ms,
        // judged on the pending age bound, still steps.
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        Sample zero = clean(); zero.d_known = 0;
        for (int i = 0; i < 8; i++) {
            const uint64_t t = 100 + i * 1100;
            l.tick(custom(5, 5, 0, 10.0), true, t);
            for (uint64_t tt = t + 100; tt <= t + 1000; tt += 100)
                l.tick(zero, true, tt);
        }
        CHECK(l.rung() == 2);
    }
    {
        // R2b width earns under sparse delivery too.
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100) l.tick(lossy(15), true, t);
        CHECK(l.rung() == 2 && !l.width_capped());
        Sample zero = clean(); zero.d_known = 0;
        for (uint64_t tt = 400; tt < 1800; tt += 100) l.tick(zero, true, tt);
        l.tick(lossy(15), true, 1800);
        CHECK(!l.width_capped());
        for (uint64_t tt = 1900; tt < 3300; tt += 100) l.tick(zero, true, tt);
        l.tick(lossy(15), true, 3300);       // entry + 3000, sustained
        CHECK(l.width_capped());
    }
    // Reset aborts an episode with no event (run 107).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy_margin(15, 10.0), true, 100);
        auto e = l.link_up(200);
        CHECK(!e.changed && !e.burst_ended && l.rung() == 0 &&
              l.confirm_x10() == 0);
        e = l.tick(clean(), true, 300);
        CHECK(!e.burst_ended && l.rung() == 0);
    }
    // Burst held while rung-change inhibited (run 109): episode
    // records inhibited, ends ignored when credit decays.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);  // initial window served
        for (int i = 0; i < 4; i++) l.tick(lossy(3), true, t + i * 100);
        CHECK(l.rung() == 1);               // inhibit starts here
        l.tick(lossy_margin(15, 10.0), true, t + 400);
        l.tick(with_margin(10.0), true, t + 500);  // echo leaks
        Ladder::Event e;
        bool ended = false;
        for (uint64_t tt = t + 600; tt <= t + 4400; tt += 100) {
            auto ev = l.tick(with_margin(10.0), true, tt);
            if (ev.burst_ended) { e = ev; ended = true; }
        }
        CHECK(ended && e.burst_ignored && e.burst_ticks == 1);
        CHECK(e.burst_inhibited && l.rung() == 1);
    }
    // Recovery/up unchanged after an ignored burst (run 109):
    // burst at R1 ignored, clean proof still up-steps on dwell.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100) l.tick(lossy(3), true, t);
        CHECK(l.rung() == 1);
        uint64_t t = run_clean(l, 400, 5600);
        l.tick(lossy_margin(15, 10.0), true, t);       // want R2 burst
        l.tick(with_margin(10.0), true, t + 100);      // echo leaks
        Ladder::Event e;
        bool ended_ignored = false;
        for (uint64_t tt = t + 200; tt <= 10200; tt += 100) {
            e = l.tick(with_margin(10.0), true, tt);
            ended_ignored |= e.burst_ended && e.burst_ignored;
        }
        CHECK(ended_ignored && l.rung() == 1);  // dwell not yet served
        e = l.tick(with_margin(10.0), true, 10300);
        CHECK(e.changed && l.rung() == 0);  // up on the usual dwell
    }
    // Episode fields survive an up-step on the ending tick
    // (run 109): credit decays to zero exactly as dwell serves,
    // the Event carries both the recovery and the ignored episode.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100) l.tick(lossy(3), true, t);
        CHECK(l.rung() == 1);
        uint64_t t = run_clean(l, 400, 8900);
        l.tick(lossy_margin(15, 10.0), true, t);       // held, want R2
        Ladder::Event e;
        for (uint64_t tt = t + 100; tt <= 10300; tt += 100)
            e = l.tick(with_margin(10.0), true, tt);
        CHECK(e.changed && e.from == 1 && e.to == 0 && l.rung() == 0);
        CHECK(e.burst_ended && e.burst_ignored && e.burst_ticks == 1);
    }
    // run109_periodic_duty_steps: 20/20/0/0 resent pattern at
    // good margin accumulates duty credit and steps R1 (~1.7 s)
    // instead of evading forever (audit C15).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        Ladder::Event e;
        uint64_t step_t = 0;
        for (uint64_t t = 100; t <= 4000 && !step_t; t += 100) {
            const bool bad = (t / 100) % 4 == 1 || (t / 100) % 4 == 2;
            e = l.tick(bad ? lossy_margin(6, 10.0) : with_margin(10.0),
                       true, t);
            if (e.changed) step_t = t;
        }
        CHECK(step_t && step_t <= 2000 && l.rung() == 1);
        CHECK(e.burst_ended && !e.burst_ignored);
        CHECK(std::strcmp(e.why, "resend duty sustained") == 0);
    }
    // Isolated short bursts separated by clean evidence decay
    // fully and never step, however often they repeat at low duty.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = 100;
        for (int rep = 0; rep < 3; rep++) {
            l.tick(lossy_margin(15, 10.0), true, t);
            l.tick(lossy_margin(15, 10.0), true, t + 100);
            for (uint64_t tt = t + 200; tt < t + 5000; tt += 100)
                l.tick(with_margin(10.0), true, tt);
            t += 5000;
            CHECK(l.rung() == 0 && l.confirm_x10() == 0);
        }
    }
    // run109_mixed_contribution_stages_r1_then_r2: 7% resent +
    // 2% stall + max FEC sums past R2 but loss alone only
    // justifies R1, so it stages to R1, then earns R2 on the
    // second confirmation stage - never trapped at R1.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 700; t += 100)
            l.tick(custom(300, 21, 6, 10.0, 0.10), true, t);
        CHECK(l.rung() == 0);
        auto e = l.tick(custom(300, 21, 6, 10.0, 0.10), true, 800);
        CHECK(e.changed && l.rung() == 1);   // staged, no skip
        for (uint64_t t = 900; t <= 1500; t += 100)
            l.tick(custom(300, 21, 6, 10.0, 0.10), true, t);
        CHECK(l.rung() == 1);                // second stage confirming
        e = l.tick(custom(300, 21, 6, 10.0, 0.10), true, 1600);
        CHECK(e.changed && l.rung() == 2);   // second stage served
        for (uint64_t t = 1700; t <= 4000; t += 100)
            l.tick(custom(300, 21, 6, 10.0, 0.10), true, t);
        CHECK(l.rung() == 2 && !l.width_capped());
        l.tick(custom(300, 21, 6, 10.0, 0.10), true, 4100);
        CHECK(l.width_capped());             // R2 entry + 2500
    }
    // run109_mixed_general_not_trapped: sustained mixed evidence
    // at poor margin reaches R2 and stays, over a long horizon.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100)
            l.tick(custom(100, 14, 1, 3.0), true, t);
        CHECK(l.rung() == 1);                // staged R1 at +300
        for (uint64_t t = 400; t <= 500; t += 100)
            l.tick(custom(100, 14, 1, 3.0), true, t);
        CHECK(l.rung() == 1);
        auto e = l.tick(custom(100, 14, 1, 3.0), true, 600);
        CHECK(e.changed && l.rung() == 2);   // second stage at +600
        for (uint64_t t = 700; t <= 60000; t += 100)
            l.tick(custom(100, 14, 1, 3.0), true, t);
        CHECK(l.rung() == 2 && l.width_capped());
    }
    // run109_tiny_denominator_accumulates: 3 known frames a tick
    // pend until the denominator is meaningful; judgement ticks
    // then confirm normally instead of quantising into a want.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100) {
            auto e = l.tick(custom(3, 3, 0, 10.0), true, t);
            CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 0);
        }
        auto e = l.tick(custom(3, 3, 0, 10.0), true, 400);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 10);
        for (uint64_t t = 500; t <= 3100; t += 100)
            l.tick(custom(3, 3, 0, 10.0), true, t);
        CHECK(l.rung() == 0 && l.confirm_x10() == 70);
        e = l.tick(custom(3, 3, 0, 10.0), true, 3200);
        CHECK(e.changed && l.rung() == 2);  // 8 judged bad samples
    }
    // run109_stale_margin_not_good: margin older than the
    // freshness bound cannot burst-classify; general confirm runs.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        Sample s = lossy_margin(15, 10.0);
        s.margin_age_ms = link_fallback::kMarginFreshMs + 100;
        l.tick(s, true, 100);
        l.tick(s, true, 200);
        auto e = l.tick(s, true, 300);
        CHECK(e.changed && l.rung() == 2 && !e.burst_ended);
    }
    // run109_fec_age_excluded: stale FEC corroboration is absent
    // evidence and cannot push a want over the threshold.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        Sample s = custom(1000, 64, 0, 10.0, 0.05);
        s.fec_age_ms = link_fallback::kFecFreshMs + 500;
        for (uint64_t t = 100; t <= 1000; t += 100) {
            auto e = l.tick(s, true, t);
            CHECK(!e.changed && l.rung() == 0);
        }
    }
    // run109_flap_prior_r1: short flap from R2 restarts at R1
    // (no width), long outage and explicit start restart at R0.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100) l.tick(lossy(15), true, t);
        CHECK(l.rung() == 2);
        for (uint64_t t = 400; t <= 600; t += 100)
            l.tick(lossy(15), false, t);    // outage holds rung
        CHECK(l.rung() == 2);
        auto e = l.link_up(700);            // flap: prior R1
        CHECK(e.changed && e.from == 2 && e.to == 1 && l.rung() == 1);
        CHECK(std::strcmp(e.why, "link up (flap prior R1)") == 0);
        CHECK(!l.width_capped());
        l.tick(lossy(15), true, 800);       // still bad: confirms again
        l.tick(lossy(15), true, 900);
        CHECK(l.rung() == 1 && l.r2_confirm_x10() == 20);
        l.tick(lossy(15), true, 1000);
        CHECK(l.rung() == 2);
        l.tick(lossy(15), false, 1100);     // outage again
        e = l.link_up(11300);               // long outage: R0 start
        CHECK(e.changed && e.to == 0 && l.rung() == 0);
        for (uint64_t t = 11400; t <= 11600; t += 100)
            l.tick(lossy(15), true, t);
        CHECK(l.rung() == 2);
        l.set_mode(Mode::LockR0, 11700);
        e = l.set_mode(Mode::Auto, 11800);  // explicit start: R0
        CHECK(e.changed && l.rung() == 0);
    }
    // run109_margin_floor_not_staged_by_delivery: delivery R1
    // confirmation landing on the tick the R2 floor sustains must
    // not step R1 and inhibit the floor for 5 s.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        uint64_t t = run_clean(l, 100, 10100);  // initial window served
        const uint64_t s0 = t;
        for (uint64_t tt = s0; tt <= s0 + 1700; tt += 100)
            l.tick(with_margin(0.4), true, tt);
        CHECK(l.margin_floor() == 0 && l.rung() == 0);
        l.tick(lossy_margin(3, 0.4), true, s0 + 1800);
        l.tick(lossy_margin(3, 0.4), true, s0 + 1900);
        CHECK(l.rung() == 0 && l.confirm_x10() == 20);
        auto e = l.tick(lossy_margin(3, 0.4), true, s0 + 2000);
        CHECK(e.changed && l.rung() == 2 && l.margin_floor() == 2);
        CHECK(std::strcmp(e.why, "sustained low margin") == 0);
    }
    // run109_sparse_ticks_still_step: housekeeping stalls stretch
    // ticks past the gap bound, but each delivery sample's deltas
    // cover the gap, so credit is retained and collapse steps.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy(15), true, 100);
        l.tick(lossy(15), true, 200);
        CHECK(l.confirm_x10() == 20 && l.r2_confirm_x10() == 20);
        auto e = l.tick(lossy(15), true, 2000);  // gap, aggregated bad
        CHECK(e.changed && l.rung() == 2 && l.confirm_x10() == 30);
    }
    for (uint64_t period : {1100ULL, 2000ULL}) {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(custom(100, 25, 0, 3.0), true, period);
        l.tick(custom(100, 25, 0, 3.0), true, 2 * period);
        CHECK(l.rung() == 0);
        auto e = l.tick(custom(100, 25, 0, 3.0), true, 3 * period);
        CHECK(e.changed && l.rung() == 2);
    }
    // run109_pending_judges_on_age_bound: tiny deltas followed by
    // zero-known ticks judge at the pending age bound instead of
    // spanning an unbounded window.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(custom(3, 3, 0, 10.0), true, 100);
        Sample zero = clean(); zero.d_known = 0;
        for (uint64_t t = 200; t <= 1000; t += 100) {
            auto e = l.tick(zero, true, t);
            CHECK(!e.changed && l.confirm_x10() == 0);
        }
        auto e = l.tick(zero, true, 1100);  // pending age 1000: judge
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 10);
    }
    // run109_tiny_pending_classified_at_arrival: tiny good-margin
    // evidence judged 1 s later, when the margin stamp has aged
    // past freshness, still confirms as burst class (8 samples),
    // not general (3).
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (int i = 0; i < 8; i++) {
            const uint64_t t = 100 + i * 1100;
            l.tick(custom(5, 5, 0, 10.0), true, t);
            for (uint64_t tt = t + 100; tt <= t + 1000; tt += 100) {
                Sample zero = clean(); zero.d_known = 0;
                zero.margin_db = 10.0;
                zero.margin_age_ms = tt - t;  // producer stamp ageing
                l.tick(zero, true, tt);
            }
            if (i < 7) CHECK(l.rung() == 0);
        }
        CHECK(l.rung() == 2);
    }
    // run109_tiny_pending_survives_invalid_intermediates: pending
    // deltas are not dropped by stale/margin-only ticks.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (int i = 0; i < 8; i++) {
            const uint64_t t = 100 + i * 1100;
            l.tick(custom(5, 5, 0, 10.0), true, t);
            for (uint64_t tt = t + 100; tt <= t + 1000; tt += 100)
                l.tick(margin_only(10.0), true, tt);
            if (i < 7) CHECK(l.rung() == 0);
        }
        CHECK(l.rung() == 2);
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (int i = 0; i < 3; i++) {
            const uint64_t t = 100 + i * 1100;
            l.tick(custom(9, 9, 0, 3.0), true, t);
            for (uint64_t tt = t + 100; tt <= t + 1000; tt += 100)
                l.tick(stale(), true, tt);
            if (i < 2) CHECK(l.rung() == 0);
        }
        CHECK(l.rung() == 2);                // general, 3rd sample
    }
    // run109_expiry_on_judged_arrival_after_gap: no ticks during
    // a >5 s gap - stale credit/R2b clock expire on the judged
    // arrival tick itself, not complete on it.
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        l.tick(lossy(15), true, 100);
        l.tick(lossy(15), true, 200);
        CHECK(l.confirm_x10() == 20);
        auto e = l.tick(lossy(15), true, 10200);  // 10 s tick-less gap
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 10);
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 700; t += 100)
            l.tick(lossy_margin(15, 10.0), true, t);
        CHECK(l.rung() == 0 && l.confirm_x10() == 70);
        auto e = l.tick(lossy_margin(15, 10.0), true, 20700);
        CHECK(!e.changed && l.rung() == 0 && l.confirm_x10() == 10);
        CHECK(e.burst_ended && !e.burst_ignored && e.burst_ticks == 7);
    }
    {
        Ladder l;
        l.set_mode(Mode::Auto, 0);
        for (uint64_t t = 100; t <= 300; t += 100) l.tick(lossy(15), true, t);
        CHECK(l.rung() == 2 && !l.width_capped());
        l.tick(lossy(15), true, 20300);      // 20 s tick-less gap
        CHECK(l.rung() == 2 && !l.width_capped());
    }
    // Run108 rename compatibility: mode values and capability
    // acceptance are unchanged. New air advertises linkfallback=1;
    // run104/run107 air advertises only the legacy token.
    CHECK(static_cast<int>(Mode::Off) == 0);
    CHECK(static_cast<int>(Mode::Auto) == 1);
    CHECK(static_cast<int>(Mode::LockR0) == 2);
    CHECK(link_fallback::capability_advertised("linkfallback", "1"));
    CHECK(link_fallback::capability_advertised("race", "1"));
    CHECK(!link_fallback::capability_advertised("linkfallback", "0"));
    CHECK(!link_fallback::capability_advertised("race", "0"));
    CHECK(!link_fallback::capability_advertised("linkfallback", ""));
    CHECK(!link_fallback::capability_advertised("other", "1"));

    // Actuation table is the design's R0-R2.
    CHECK(link_fallback::kRungs[0].share_permille == 500 && link_fallback::kRungs[0].retx_cap_frames == 2);
    CHECK(link_fallback::kRungs[1].share_permille == 420 && link_fallback::kRungs[1].focus_qp);
    CHECK(link_fallback::kRungs[2].share_permille == 360 && link_fallback::kRungs[2].mcs_cap == 6 &&
          link_fallback::kRungs[2].width_cap_mhz == 20 && link_fallback::kRungs[2].degraded_hold_s == 5);

    printf("link_fallback: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
