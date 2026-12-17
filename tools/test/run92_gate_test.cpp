// Run92 delivery gate: Late1 armed judged seconds offset moves,
// population invariant, jump no reacquire, constant slack.
#include "display/late_target.hpp"
#include "display/late_fraction.hpp"
#include "display/clock_lock.hpp"
#include "display/tear_fallback.hpp"
#include <cmath>
#include <cstdio>
static int fails=0;
#define CHECK(c,m) do{if(!(c)){++fails;std::printf("GATE FAIL %s\n",m);}else std::printf("GATE PASS %s\n",m);}while(0)
int main(){
 // Late1%: commanded -> controller mode -> offset slews
 display::LateTarget lt; lt.set_mode(1);
 CHECK(lt.mode_pct()==1,"late1 controller armed not silent mode0");
 double prev=0; bool moved=false, step_ok=true;
 for(int i=0;i<20;++i){display::LateTarget::Input in;in.now_s=i*5;in.tear_racing=true;in.inner_settled=true;in.strip_window_valid=true;in.strip_fill=0.98;in.strip_late_frac=0.0;in.strip_total=14400;auto o=lt.tick(in);if(o.offset_us<prev)moved=true;if(std::fabs(o.delta_us)>100)step_ok=false;prev=o.offset_us;}
 CHECK(moved && lt.offset_us()<=-500,"late1 offset moves judged seconds");
 CHECK(step_ok,"late slew bounded");
 // Population invariant: pic diagnostic recon + strip slots
 // (superseded pictures contribute missing strip slots).
 display::LateFraction lf;
 for(int i=0;i<3600;++i){if(i%50==0)lf.add_superseded(i/60.0,4);else{double x=i%97==0?-100:3000;for(int si=0;si<4;++si)lf.add_strip(i/60.0,x,true,si);lf.add_adopted(i/60.0,x,false);}}
 auto w=lf.window(59.99,60);
 std::printf("pop pic-total %u adopted %u superseded %u strip-total %u strip-late-frac %.3f valid %d\n",w.pic_total,w.pic_adopted,w.pic_superseded,w.strip_total,w.strip_late_frac,w.valid);
 CHECK(w.pic_adopted>0 && w.pic_fill>0.9 && w.strip_total==14400 && w.valid,"population pic/strip fill");
 // Base beam target constant 4ms (run101; Slack Floor deleted run98)
 CHECK(display::kBaseBeamTargetUs==4000 &&
       display::effective_beam_target_us()==4000,
       "base beam target constant 4ms run101");

 // Run93 real pending consumer wiring
 { display::LatePending lp; display::LateTarget c;
   CHECK(lp.command(1) && lp.consume(c)==1 && c.mode_pct()==1 && !lp.wiring_fault(c),
         "run93 pending consumer arms mode1");
   CHECK(lp.command(0) && lp.consume(c)==0 && c.mode_pct()==0,"run93 pending disarm"); }
 // Late missing reconciliation. Run113: strip count is
 // explicit (the strips=0 default that let slots vanish
 // from the strip denominator is deleted); missing and
 // superseded pictures contribute their slots, class-tagged.
 { display::LateFraction m;
   for(int i=0;i<100;++i)m.add_adopted(59.0+i/600.0,3000,false);
   for(int i=0;i<10;++i)m.add_missing(59.5+i/600.0,4,display::LateMissingClass::Unjudged);
   for(int i=0;i<5;++i)m.add_superseded(59.8+i/600.0,4);
   auto mw=m.window(60,60);
   CHECK(mw.pic_total==115 && mw.pic_missing==10 && mw.pic_late==15 &&
         mw.pic_adopted+mw.pic_superseded+mw.pic_missing==mw.pic_total,
         "run93 pic denominator recon missing=late (diagnostic)");
   CHECK(mw.strip_missing==60 && mw.strip_total==60 &&
         mw.strip_missing_by[int(display::LateMissingClass::Unjudged)]==40 &&
         mw.strip_missing_by[int(display::LateMissingClass::SupersededAbsent)]==20,
         "run113 missing/superseded slots counted by class, never vanish"); }
 // Jump event-switch / unqualified / near-edge segment no pulse
 auto feed=[&](display::ClockLock& cl,double slack,int ev,bool qual,double t){
   return cl.update(t,slack,16667,qual,ev,false); };
 { display::ClockLock cl(-190); cl.set_settle_mode(2);
   cl.seed_saved_rate(-190);
   for(int i=0;i<40;++i)feed(cl,6000,2,true,i);
   unsigned j=cl.jump_count();
   feed(cl,12700,0,true,40);  // degraded whole median step
   CHECK(cl.jump_count()==j && cl.jump_correction_us()==0,
         "run93 event-switch no spurious jump");
   feed(cl,6000,2,true,41);
   CHECK(cl.jump_count()==j,"run93 event restore no jump"); }
 { display::ClockLock cl(-190); cl.seed_saved_rate(-190);
   for(int i=0;i<40;++i)feed(cl,6000,2,true,i);
   unsigned j=cl.jump_count();
   feed(cl,3000,2,false,40);
   CHECK(cl.jump_count()>j && cl.jump_correction_us()==0 && cl.pending_jump_us()!=0,
         "run95 unqualified latch segment no immediate pulse");
   // target delta sum
   cl.note_target_step(2000); cl.note_target_step(-3000);
   feed(cl,6000,2,true,41);
   CHECK(cl.last_target_delta_us()==-1000,"run93 target delta summed");
   CHECK(cl.acquire_entries()>=1,"run93 acquire entries nonzero"); }
 // STANDARD inner settled honest + long fit base bounded
 { display::ClockLock cl(-190); cl.set_settle_mode(0);
   CHECK(!cl.inner_settled(),"run93 standard unestimated not settled");
   for(int i=0;i<60;++i)feed(cl,6000,2,true,i);
   std::printf("standard base %.1f settled %d err %.0f\n",cl.base_ppm(),cl.inner_settled(),cl.last_err_us());
   CHECK(!cl.inner_settled(),"run93 standard never inner-settled (SCHED pinned)"); }
 std::printf(fails?"run92 gate FAILED %d\n":"run92 gate PASS\n",fails);
 return fails?1:0;
}
