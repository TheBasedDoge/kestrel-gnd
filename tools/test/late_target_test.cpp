// Late-band target actuation (display/late_target.hpp, run 90):
// default OFF today-exact, null integral, slow slew, deadband,
// safety raise independent, clamps loud, mutual manual phase.
#include <cmath>
#include <cstdio>
#include "display/late_target.hpp"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { ++fails; \
    std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, m); } } while (0)

using display::LateTarget;
static LateTarget::Input good() {
    LateTarget::Input in;
    in.now_s = 100; in.tear_racing = true;
    in.window_valid = true; in.fill = 1.0;
    in.inner_settled=true; in.late_frac=0.05; in.total=3600;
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
    CHECK(display::late_effective_target_us(4000, 0) == 4000 &&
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
              o.offset_us == 50, "integral slew cap 50/5s");
        auto in = good(); in.now_s += 5; in.late_frac = 0.022;
        o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Deadband &&
              o.offset_us == 50, "deadband holds");
        in.now_s += 5; in.late_frac = 0.0;
        o = lt.tick(in);
        CHECK(o.offset_us == 0, "integral slew down");
    }
    {   // Holds: filling, degraded, manual phase, disagree.
        LateTarget lt; lt.set_mode(5);
        auto in = good(); in.fill = 0.5;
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
        for(int i=0;i<30;++i){auto g=good(); g.now_s+=i*5; lt.tick(g);} // offset 1500
        auto in = good(); in.now_s += 5;
        in.window_valid = false; in.fill = 0;
        in.severe_win = 25;
        auto o = lt.tick(in);
        CHECK(o.state == LateTarget::State::SafetyRaise &&
              o.offset_us == 2000 && lt.safety_raises() == 1,
              "safety raise");
        in = good(); in.now_s += 10; in.late_frac = 0.0;
        o = lt.tick(in);
        CHECK(o.state == LateTarget::State::Holding &&
              o.offset_us == 2000, "safety pause blocks lowering");
        in.now_s += 61;
        o = lt.tick(in);
        CHECK(o.offset_us == 1950, "lowering resumes after pause");
        in = good(); in.repeat_pct = 20; in.now_s += 5;
        o = lt.tick(in);
        CHECK(o.state == LateTarget::State::SafetyRaise,
              "repeat safety");
    }
    {   // Clamp watchdog + link loss + mode reset.
        LateTarget lt; lt.set_mode(2);
        LateTarget::Input in;
        double prev=0; for(int i=0;i<220;++i){ in=good(); in.now_s=100+i*5; auto o=lt.tick(in); CHECK(std::fabs(o.delta_us)<=500,"disarm step"); if(o.state==LateTarget::State::WatchdogDisarm) CHECK(std::fabs(o.delta_us)<=50,"disarm ramp step"); prev=o.offset_us; } (void)prev;
        CHECK(lt.mode_pct()==0 && lt.offset_us()==0 &&
              lt.clamp_hits()>=1, "clamp watchdog disarms");
        lt.set_mode(5); lt.tick(good());
        lt.link_loss();
        CHECK(lt.mode_pct()==0 && lt.offset_us()==0, "link loss reverts");
        lt.set_mode(99);
        CHECK(lt.mode_pct() == 0, "invalid mode off");
    }
    {   // Run92 safety once/episode, disturbance freeze no disarm.
        LateTarget lt; lt.set_mode(2);
        for(int i=0;i<5;++i){auto in=good(); in.now_s=1000+i*5; in.severe_win=25; lt.tick(in);}
        CHECK(lt.safety_raises()==1 && lt.offset_us()==500, "safety ratchet");
        LateTarget lf; lf.set_mode(2);
        for(int i=0;i<10;++i){auto in=good(); in.now_s=2000+i*5; in.inner_settled=false; lf.tick(in);
            in.inner_settled=true; lf.tick(in);}
        CHECK(lf.mode_pct()==2, "disturbance freeze disarmed");
    }
    if (fails) { std::printf("%d fails\n", fails); return 1; }
    std::printf("late_target_test PASS\n");
    return 0;
}
