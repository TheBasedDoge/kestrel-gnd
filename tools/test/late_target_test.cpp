// Late-strip target actuation (display/late_target.hpp;
// run112 strip consistency): default OFF today-exact, direct
// pooled strip-quantile fit, strip-fraction error/deadband/
// watchdog/fallback, tail-count gate, clamps loud, mutual
// manual phase. Picture fractions have no input here.
#include <cmath>
#include <cstdio>
#include <string>
#include "display/late_target.hpp"
#include "display/late_fraction.hpp"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { ++fails; \
    std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, m); } } while (0)

using display::LateTarget;
static LateTarget::Input good() {
    LateTarget::Input in;
    in.now_s = 100; in.tear_racing = true;
    in.strip_window_valid = true; in.strip_fill = 1.0;
    in.inner_settled=true; in.strip_late_frac=0.05; in.strip_total=14400;
    in.strip_fit_tail_n=100;  // above tail gate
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
        auto in = good(); in.now_s += 5; in.strip_late_frac = 0.022;
        o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Deadband &&
              o.offset_us == 200, "deadband holds");
        in.now_s += 5; in.strip_late_frac = 0.0;
        o = lt.tick(in);
        CHECK(o.offset_us > 100 && o.offset_us < 200, "lower slew asymmetric antiwindup %");
    }
    {   // Holds: filling, degraded, manual phase, disagree.
        LateTarget lt; lt.set_mode(5);
        auto in = good(); in.strip_fill = 0.4;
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
        in.strip_window_valid = false; in.strip_fill = 0;
        in.severe_win = 25;
        auto o = lt.tick(in);
        double sev_off=o.offset_us; CHECK(sev_off > 500, "severe log-only no kickback");
        in = good(); in.now_s += 10; in.strip_late_frac = 0.0;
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
            in.strip_fit_valid=true;in.strip_fit_n=2400;in.strip_fit_fill=1.0;in.strip_fit_quantile_us=2600;in.strip_late_frac=0.0;
            in.strip_fit_raw_offset_us = -1000 - lt.offset_us();  // closed loop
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
                    w.strip_fill, w.strip_raw_offset_us[0]);
        CHECK(w.strip_total == 4800 && w.strip_missing == 2400,
              "superseded strip slots in denominator");
        CHECK(w.strip_missing_frac > 0.10, "missing floor visible");
        LateTarget lt; lt.set_mode(1);
        auto in = good(); in.strip_fit_valid = true; in.strip_fit_n = w.strip_n;
        in.strip_fit_fill = w.strip_fill; in.strip_fit_missing_frac = w.strip_missing_frac;
        in.strip_fit_unreachable = w.strip_unreachable[0];
        in.strip_fit_tail_n = w.strip_tail_n[0];
        in.strip_fit_raw_offset_us = w.strip_raw_offset_us[0];
        auto o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Holding && o.offset_us == 0 &&
                  std::string(o.hold_reason) == "fit-unreachable-missing",
              "missing-heavy fit holds unreachable, no tighten");
        // Direct pooled pricing: geometry medians differ; the
        // pooled 1% quantile sits in strip3's own tail.
        display::LateFraction rf; rf.set_expected_strips(4);
        const double med[4] = {8000, 5000, 2000, -1000};
        for (int i = 0; i < 600; ++i)
            for (int si = 0; si < 4; ++si)
                rf.add_strip(i / 60.0, med[si] + ((i % 11) - 5) * 100.0,
                             true, si);
        auto rw = rf.window(9.99, 10);
        std::printf("direct worst-strip %d med3 %.0f q1 %.0f raw %.0f strip-frac %.3f\n",
                    rw.worst_strip, rw.strip_median_by_us[3],
                    rw.strip_quantile_us[0], rw.strip_raw_offset_us[0],
                    rw.strip_late_frac);
        CHECK(rw.worst_strip == 3 &&
                  std::fabs(rw.strip_median_by_us[3] + 950) < 200,
              "worst strip identity/median log-only");
        CHECK(rw.strip_quantile_us[0] < -1300 &&
              rw.strip_raw_offset_us[0] > 1300 &&
              std::fabs(rw.strip_late_frac - 0.25) < 0.01,
              "direct pooled quantile actuates");
        // Sign watchdog armed on fit path.
        LateTarget wt; wt.set_mode(1);
        auto wi = good(); wi.strip_fit_valid = true; wi.strip_fit_n = 2400;
        wi.strip_fit_fill = 1; wi.strip_fit_raw_offset_us = -2000;
        wi.strip_late_frac = 0.0; wt.tick(wi);
        CHECK(wt.offset_us() < 0, "watchdog setup negative offset");
        wi.now_s += 5; wi.strip_late_frac = 0.10;  // >>1%+2pp
        auto wo = wt.tick(wi);
        CHECK(wo.state == LateTarget::State::WatchdogDisarm,
              "sign watchdog armed despite strip_fit_valid");
        // Pending running truth + disarm delta accounting.
        display::LatePending lp; LateTarget c;
        CHECK(lp.command(1) && lp.consume(c) == 1 && lp.running.load() == 1,
              "pending running truth");
        lp.note_disarm();
        CHECK(lp.command(1), "re-pick same pct after disarm re-pends");
        double delta = 0; lp.consume(c, &delta);
        CHECK(c.mode_pct() == 1, "re-arm consumes");
    }

    {   // Tail-count gate (bench-tunable kMinStripTailN=20):
        // tail 19 holds loud, tail 20 actuates, same price.
        LateTarget lt; lt.set_mode(1);
        auto in = good(); in.strip_fit_valid = true;
        in.strip_fit_n = 2400; in.strip_fit_fill = 1.0;
        in.strip_fit_raw_offset_us = 1000; in.strip_late_frac = 0.01;
        in.strip_fit_tail_n = 19;
        auto o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Holding &&
                  std::string(o.hold_reason) == "fit-tail-low" &&
                  o.offset_us == 0,
              "tail_n<20 holds loud fit-tail-low");
        in.now_s += 5; in.strip_fit_tail_n = 20;
        o = lt.tick(in);
        CHECK(o.state != LateTarget::State::Holding && o.delta_us > 0,
              "tail_n==20 actuates");
    }
    {   // INCONSISTENCY strip3-only-tail actuating timeline:
        // picture late 2% at q=1% would raise; strip late
        // 0.5% prices tighten and the fit follows strip.
        display::LateFraction lf;
        for (int i = 0; i < 600; ++i) {
            const double t = i / 60.0;
            const double s3 = i % 50 == 0 ? -1000 : 3000;
            for (int si = 0; si < 3; ++si) lf.add_strip(t, 3000, true, si);
            lf.add_strip(t, s3, true, 3);
            lf.add_adopted(t, s3, false);
        }
        const auto w = lf.window(9.99, 10);
        LateTarget lt; lt.set_mode(1);
        auto in = good();
        in.strip_late_frac = w.strip_late_frac;
        in.strip_total = w.strip_total;
        in.strip_fit_valid = true; in.strip_fit_n = w.strip_n;
        in.strip_fit_fill = w.strip_fill;
        in.strip_fit_missing_frac = w.strip_missing_frac;
        in.strip_fit_unreachable = w.strip_unreachable[0];
        in.strip_fit_tail_n = w.strip_tail_n[0];
        in.strip_fit_raw_offset_us = w.strip_raw_offset_us[0];
        in.strip_fit_quantile_us = w.strip_quantile_us[0];
        auto o = lt.tick(in);
        CHECK(w.pic_late_frac > 0.01 && o.delta_us < 0,
              "strip3-only fit tightens on strip price");
    }
    {   // INCONSISTENCY watchdog-strip-vs-picture timeline:
        // offset negative, picture late > q+2pp but strip
        // late on target (strip3-only tail) => no disarm.
        // Strip late > q+2pp => disarm, same offset sign.
        display::LateFraction lf;
        for (int i = 0; i < 600; ++i) {
            const double t = i / 60.0;
            const double s3 = i % 12 == 0 ? -1000 : 3000;
            for (int si = 0; si < 3; ++si) lf.add_strip(t, 3000, true, si);
            lf.add_strip(t, s3, true, 3);
            lf.add_adopted(t, s3, false);
        }
        const auto w = lf.window(9.99, 10);
        CHECK(w.pic_late_frac > 0.03 && w.strip_late_frac <= 0.03,
              "watchdog fixture pic>q+2pp strip on target");
        LateTarget lt; lt.set_mode(1);
        auto in = good(); in.strip_fit_valid = true;
        in.strip_fit_n = 2400; in.strip_fit_fill = 1.0;
        in.strip_fit_raw_offset_us = -2000; in.strip_late_frac = 0.0;
        lt.tick(in);
        CHECK(lt.offset_us() < 0, "watchdog setup negative offset");
        in.now_s += 5; in.strip_late_frac = w.strip_late_frac;
        in.strip_total = w.strip_total;
        auto o = lt.tick(in);
        CHECK(o.state != LateTarget::State::WatchdogDisarm,
              "picture excursion alone never disarms");
        in.now_s += 5; in.strip_late_frac = 0.035;  // >1%+2pp
        o = lt.tick(in);
        CHECK(o.state == LateTarget::State::WatchdogDisarm,
              "strip excursion disarms");
    }
    {   // INCONSISTENCY fallback-strip-definition timeline:
        // fit invalid; fallback integral reads strip fraction
        // only. Strip 0.5% at q=1% (picture would be 2% in
        // the strip3-only fixture) holds in deadband, never
        // raises; strip 3% raises slew-capped.
        LateTarget lt; lt.set_mode(1);
        auto in = good(); in.strip_fit_valid = false;
        in.strip_late_frac = 0.005; in.strip_total = 2400;
        auto o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Deadband &&
                  o.offset_us == 0,
              "fallback deadband on strip frac");
        in.now_s += 5; in.strip_late_frac = 0.03;
        o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Slewing && o.delta_us > 0,
              "fallback raises on strip frac");
        // Error/deadband readout is strip-defined too.
        CHECK(o.error_pp > 1.9 && o.error_pp < 2.1,
              "fallback error_pp strip-defined");
    }

    if (fails) { std::printf("%d fails\n", fails); return 1; }
    std::printf("late_target_test PASS\n");
    return 0;
}
