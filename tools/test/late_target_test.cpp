// Late-band target actuation (display/late_target.hpp, run 90):
// default OFF today-exact, null integral, slow slew, deadband,
// safety raise independent, clamps loud, mutual manual phase.
#include <cmath>
#include <cstdio>
#include "display/late_target.hpp"
#include "display/late_fraction.hpp"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { ++fails; \
    std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, m); } } while (0)

using display::LateTarget;
static LateTarget::Input good() {
    LateTarget::Input in;
    in.now_s = 100; in.tear_racing = true;
    in.window_valid = true; in.fill = 1.0;
    in.inner_settled=true; in.late_frac=0.05; in.total=3600;
    in.fit_lock_offset_n=10;  // run100 lock-offset sample present
    return in;
}

int main() {
    CHECK(display::valid_late_target_pct(0) &&
          display::valid_late_target_pct(1) &&
          display::valid_late_target_pct(2) &&
          display::valid_late_target_pct(5) &&
          !display::valid_late_target_pct(10) &&
          !display::valid_late_target_pct(-1), "pct set");
    CHECK(display::late_target_candidate_index(1) == 0 &&
          display::late_target_candidate_index(2) == 1 &&
          display::late_target_candidate_index(5) == 2 &&
          display::late_target_candidate_index(0) == -1, "index");
    CHECK(display::late_effective_target_us(6000, 0) == 6000 &&
          display::late_effective_target_us(6000, -4000) == 2500 &&
          display::late_effective_target_us(6000, 5000) == 10000 &&
          display::late_effective_target_us(4000, 0) == 4000 &&
          display::late_effective_target_us(4000, 1500) == 5500 &&
          display::late_effective_target_us(4000, -3000) == 2500 &&
          display::late_effective_target_us(6000, 3000) == 9000,
          "effective clamp");

    {   // OFF: never moves, even severe.
        LateTarget lt; auto in = good(); in.severe_win = 99;
        auto o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Off && o.offset_us == 0,
              "off today-exact");
    }
    {   // Integral: late above target raises offset slew-capped.
        LateTarget lt; lt.set_mode(2);
        auto o = lt.tick(good());
        CHECK(o.state == LateTarget::State::Slewing &&
              o.offset_us == 200, "raise slew cap 200/5s asymmetric");
        auto in = good(); in.now_s += 5; in.late_frac = 0.022;
        o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Deadband &&
              o.offset_us == 200, "deadband holds");
        in.now_s += 5; in.late_frac = 0.0;
        o = lt.tick(in);
        CHECK(o.offset_us > 100 && o.offset_us < 200, "lower slew asymmetric antiwindup %");
    }
    {   // Holds: filling, degraded, manual phase, disagree.
        LateTarget lt; lt.set_mode(5);
        auto in = good(); in.fill = 0.4;
        CHECK(lt.tick(in).state == LateTarget::State::Holding &&
              lt.offset_us() == 0, "filling hold");
        in = good(); in.degraded = true;
        CHECK(lt.tick(in).state == LateTarget::State::Holding,
              "degraded hold");
        in = good(); in.manual_phase_ms = 2;
        CHECK(lt.tick(in).state == LateTarget::State::Holding,
              "manual mutual hold");
        in = good(); in.inner_settled = false;
        CHECK(lt.tick(in).state == LateTarget::State::Holding,
              "inner unsettled freeze");
    }
    {   // Safety raise immediate + lowering pause, window-free.
        LateTarget lt; lt.set_mode(2);
        for(int i=0;i<15;++i){auto g=good(); g.now_s+=i*5; lt.tick(g);} // offset 1500
        auto in = good(); in.now_s += 5;
        in.window_valid = false; in.fill = 0;
        in.severe_win = 25;
        auto o = lt.tick(in);
        double sev_off=o.offset_us; CHECK(sev_off > 500, "severe log-only no kickback");
        in = good(); in.now_s += 10; in.late_frac = 0.0;
        o = lt.tick(in);
        CHECK(o.offset_us < sev_off, "lowering not paused %"); double low_off=o.offset_us;
        in.now_s += 61;
        o = lt.tick(in);
        CHECK(o.offset_us < low_off, "lowering continues %");
        in = good(); in.repeat_pct = 20; in.now_s += 5;
        o = lt.tick(in);
        CHECK(o.offset_us > low_off, "repeat log-only, raise slew only %");
    }
    {   // Clamp watchdog + link loss + mode reset.
        LateTarget lt; lt.set_mode(2);
        LateTarget::Input in;
        double prev=0; for(int i=0;i<220;++i){ in=good(); in.now_s=100+i*5; auto o=lt.tick(in); CHECK(std::fabs(o.delta_us)<=500,"disarm step"); if(o.state==LateTarget::State::WatchdogDisarm) CHECK(std::fabs(o.delta_us)<=50,"disarm ramp step"); prev=o.offset_us; } (void)prev;
        CHECK(lt.mode_pct()==2 && lt.offset_us()==3000 &&
              lt.clamp_hits()>=1, "clamp hold not disarm");
        lt.set_mode(5); lt.tick(good());
        lt.link_loss();
        CHECK(lt.mode_pct()==0 && lt.offset_us()==0, "link loss reverts");
        lt.set_mode(99);
        CHECK(lt.mode_pct() == 0, "invalid mode off");
    }
    {   // Run92 safety once/episode, disturbance freeze no disarm.
        LateTarget lt; lt.set_mode(2);
        for(int i=0;i<5;++i){auto in=good(); in.now_s=1000+i*5; in.severe_win=25; lt.tick(in);}
        CHECK(lt.offset_us()>500, "severe no kickback, normal raise slew");
        LateTarget lf; lf.set_mode(2);
        for(int i=0;i<10;++i){auto in=good(); in.now_s=2000+i*5; in.inner_settled=false; lf.tick(in);
            in.inner_settled=true; lf.tick(in);}
        CHECK(lf.mode_pct()==2, "disturbance freeze disarmed");
    }
    {   // Run95 quantile direct: fit10s raw -1000 (run101:
        // inside -1500 authority so travel, not saturation,
        // is what is proven), update5s
        // asymmetric tighten 500/tick, in-flight accounting.
        LateTarget lt; lt.set_mode(1);
        double t=0;
        for(int i=0;i<24;++i){auto in=good();in.now_s=t;t+=5;
            in.fit_valid=true;in.fit_n=2400;in.fit_fill=1.0;in.fit_quantile_us=2600;in.late_frac=0.0;
            in.fit_raw_offset_us = -1000 - lt.offset_us();  // closed loop
            auto o=lt.tick(in);
            std::printf("quantile t%.0f offset %.0f delta %.0f\n",in.now_s,o.offset_us,o.delta_us);}
        CHECK(lt.offset_us() < -800, "quantile travel pack seconds");
        CHECK(lt.offset_us() > -1200, "quantile settles at desired, no windup");
    }

    {   // Run96 denominator: 600 good + 600 superseded pictures
        // in 10 s. Strip slots: superseded = missing strips.
        // True late floor 50% pictures; fit must hold
        // missing-heavy, never tighten.
        display::LateFraction lf; lf.set_expected_strips(4);
        for (int i = 0; i < 600; ++i) {
            const double t = i / 60.0;
            for (int si = 0; si < 4; ++si)
                lf.add_strip(t, 2000, true, si);
            lf.add_adopted(t, 2000, false);
        }
        for (int i = 0; i < 600; ++i)
            lf.add_superseded(i / 60.0, 4);
        auto w = lf.window(9.99, 10);
        std::printf("run96 denom strips %u missing %u frac %.2f fill %.2f raw1 %.0f\n",
                    w.strip_total, w.strip_missing, w.strip_missing_frac,
                    w.strip_fill, w.residual_raw_offset_us[0]);
        CHECK(w.strip_total == 4800 && w.strip_missing == 2400,
              "superseded strip slots in denominator");
        CHECK(w.strip_missing_frac > 0.10, "missing floor visible");
        LateTarget lt; lt.set_mode(1);
        auto in = good(); in.fit_valid = true; in.fit_n = w.strip_n;
        in.fit_fill = w.strip_fill; in.fit_missing_frac = w.strip_missing_frac;
        in.fit_raw_offset_us = w.residual_raw_offset_us[0];
        auto o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Holding && o.offset_us == 0,
              "missing-heavy fit holds, no tighten into tearing");
        // Residual decomposition: geometry medians differ,
        // jitter quantile separate from worst-median lock.
        display::LateFraction rf; rf.set_expected_strips(4);
        const double med[4] = {8000, 5000, 2000, -1000};
        for (int i = 0; i < 600; ++i)
            for (int si = 0; si < 4; ++si)
                rf.add_strip(i / 60.0, med[si] + ((i % 11) - 5) * 100.0,
                             true, si);
        auto rw = rf.window(9.99, 10);
        std::printf("run96 residual worst-med %.0f resid-q1 %.0f raw %.0f total-q1 %.0f\n",
                    rw.lock_worst_median_us, rw.residual_quantile_us[0],
                    rw.residual_raw_offset_us[0], rw.strip_quantile_us[0]);
        CHECK(std::fabs(rw.lock_worst_median_us + 1000) < 200,
              "lock worst median separate");
        CHECK(rw.residual_quantile_us[0] < -300 &&
              rw.residual_raw_offset_us[0] > 1000,
              "residual quantile actuates");
        // Sign watchdog armed on fit path.
        LateTarget wt; wt.set_mode(1);
        auto wi = good(); wi.fit_valid = true; wi.fit_n = 2400;
        wi.fit_fill = 1; wi.fit_raw_offset_us = -2000;
        wi.late_frac = 0.0; wt.tick(wi);
        CHECK(wt.offset_us() < 0, "watchdog setup negative offset");
        wi.now_s += 5; wi.late_frac = 0.10;  // >>1%+2pp
        auto wo = wt.tick(wi);
        CHECK(wo.state == LateTarget::State::WatchdogDisarm,
              "sign watchdog armed despite fit_valid");
        // Pending running truth + disarm delta accounting.
        display::LatePending lp; LateTarget c;
        CHECK(lp.command(1) && lp.consume(c) == 1 && lp.running.load() == 1,
              "pending running truth");
        lp.note_disarm();
        CHECK(lp.command(1), "re-pick same pct after disarm re-pends");
        double delta = 0; lp.consume(c, &delta);
        CHECK(c.mode_pct() == 1, "re-arm consumes");
    }

    if (fails) { std::printf("%d fails\n", fails); return 1; }
    std::printf("late_target_test PASS\n");
    return 0;
}
