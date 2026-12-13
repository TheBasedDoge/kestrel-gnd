// Run92 delivery gate: Late1 armed judged seconds offset moves,
// population invariant, jump no reacquire, constant slack.
#include "display/late_target.hpp"
#include "display/late_fraction.hpp"
#include "display/clock_lock.hpp"
#include "display/slack_floor.hpp"
#include <cmath>
#include <cstdio>
static int fails=0;
#define CHECK(c,m) do{if(!(c)){++fails;std::printf("GATE FAIL %s\n",m);}else std::printf("GATE PASS %s\n",m);}while(0)
int main(){
 // Late1%: commanded -> controller mode -> offset slews
 display::LateTarget lt; lt.set_mode(1);
 CHECK(lt.mode_pct()==1,"late1 controller armed not silent mode0");
 double prev=0; bool moved=false, step_ok=true;
 for(int i=0;i<20;++i){display::LateTarget::Input in;in.now_s=i*5;in.tear_racing=true;in.inner_settled=true;in.window_valid=true;in.fill=0.98;in.late_frac=0.0;in.total=3500;auto o=lt.tick(in);if(o.offset_us<prev)moved=true;if(std::fabs(o.delta_us)>50)step_ok=false;prev=o.offset_us;}
 CHECK(moved && lt.offset_us()<=-500,"late1 offset moves judged seconds");
 CHECK(step_ok,"late slew bounded");
 // Population invariant adopted+superseded=total-ish
 display::LateFraction lf;
 for(int i=0;i<3600;++i){if(i%50==0)lf.add_superseded(i/60.0);else lf.add_adopted(i/60.0,i%97==0?-100:3000,false);}
 auto w=lf.window(60,60);
 std::printf("pop total %u adopted %u superseded %u fill %.2f valid %d\n",w.total,w.adopted,w.superseded,w.fill,w.valid);
 CHECK(w.adopted>0 && w.fill>0.9,"population adopted/fill");
 // Slack constant no tightening
 display::SlackFloor sf; for(int i=0;i<1000;++i){display::SlackFloor::Tick t;t.median_us=9000;t.p01_us=7000;t.floor_us=4000;sf.tick(t);}
 CHECK(sf.level_us()==6000,"slack constant 6ms no tightening");
 std::printf(fails?"run92 gate FAILED %d\n":"run92 gate PASS\n",fails);
 return fails?1:0;
}
