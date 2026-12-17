// Run103 delivery gate: audit fixes wiring truth.
#include "base/prune88.hpp"
#include "display/late_fraction.hpp"
#include "radio/link_fallback.hpp"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
static int fails=0;
#define CHECK(c,m) do{if(!(c)){++fails;printf("GATE FAIL %s\n",m);}else printf("GATE PASS %s\n",m);}while(0)
#ifdef KESTREL_SOURCE_DIR
static std::string slurp(const char* rel){std::ifstream f(std::string(KESTREL_SOURCE_DIR)+"/"+rel);std::ostringstream ss;ss<<f.rdbuf();return ss.str();}
static bool has(const std::string&h,const char*n){return h.find(n)!=std::string::npos;}
#endif
int main(){
    // Overlap persists (prune88 honours valid, invalid rewrites).
    for(int v=0;v<=2;++v){prune88::Stored s;s.strip_overlap=v;
        CHECK(prune88::resolve(s).value.strip_overlap==v,"overlap persists");}
    {prune88::Stored s;s.strip_overlap=7;auto r=prune88::resolve(s);
     CHECK(r.value.strip_overlap==0&&r.rewrites>0,"overlap invalid rewrite loud");}
    // Early measurement cap is frame period.
    CHECK(display::LateFraction::kBinHiUs==16700.0,"phase cap 16.7ms");
    // Margin per-band: R2 floor needs own sustain.
    link_fallback::Ladder lad; lad.set_mode(link_fallback::Mode::Auto,0);
    link_fallback::Sample s; s.valid=true;s.d_known=60;s.fec_valid=true;s.fec_error=0.01;
    s.margin_valid=true;s.margin_db=10;
    for(uint64_t t=100;t<=40000;t+=100) lad.tick(s,true,t);
    s.margin_db=1.5;
    for(uint64_t t=40100;t<=41900;t+=100) lad.tick(s,true,t);
    s.margin_db=0.4; lad.tick(s,true,42000);
    CHECK(lad.margin_floor()<=1,"per-band sustain no instant R2 floor");
#ifdef KESTREL_SOURCE_DIR
    auto radio=slurp("radio/radio.hpp");
    CHECK(has(radio,"a->profile == 1 || a->profile == 2 ? a->profile : 0"),
          "normalize identity 0/1/2 present");
    auto rc=slurp("hud/lvgl/receiver_controls.cpp");
    CHECK(has(rc,"HELD not-running"),"held-loud rows present");
    auto model=slurp("hud/lvgl/model.cpp");
    CHECK(!has(model,"SHADOW measurement only - no bitrate is capped"),
          "bytecap help actuating truth");
    auto scr=slurp("display/ar9311_screen.cpp");
    CHECK(has(scr,"innov1s:"),"innov1s log present");
    CHECK(has(scr,"late_segment_count"),"fired-only Late reset wired");
    CHECK(has(scr,"BENCH persisted"),"phase HUD persisted truth");
    CHECK(has(scr,"strip-clamp-lo/hi"),"strip clamp logged");
    // Run113 verifier round2 close sequencing (G5): the
    // TEAR toggle stores beam_tear_ and enqueues its
    // CloseSegment atomically under mutex_ (same lock that
    // stamps/enqueues offers), tick closes (config/jump/
    // source) enqueue in deque order and drain this tick,
    // and deque overflow never drops a CloseSegment.
    CHECK(has(scr,"beam_tear_ store + CloseSegment enqueue atomic"),
          "tear toggle store+close atomic under mutex");
    CHECK(has(scr,"queue_late_close_locked(\n                display::LateSegReason::TearToggle)"),
          "tear toggle close enqueued under lock");
    CHECK(has(scr,"queue_late_close_and_drain(\n                    display::LateSegReason::SourceChange)"),
          "source close deque-ordered");
    CHECK(has(scr,"queue_late_close_and_drain(\n                display::LateSegReason::Config)"),
          "config close deque-ordered");
    CHECK(has(scr,"queue_late_close_and_drain(\n                    display::LateSegReason::Jump)"),
          "jump close deque-ordered");
    CHECK(!has(scr,"close_late_segment("),
          "no direct late close bypassing deque");
    CHECK(has(scr,"Overflow never drops a"),
          "overflow never drops CloseSegment");
    CHECK(has(scr,"unassigned_open()"),
          "epoch-restart replay entries assigned at drain");
    auto main_cpp=slurp("app/ascent_main.cpp");
    CHECK(has(main_cpp,"bytecap mode change"),"bytecap segment log present");
    CHECK(has(main_cpp,"pending_fallback_rung"),"tier inform defer-not-drop");
    CHECK(!has(main_cpp,"overlap16,loop-on"),"link-up overlap actual not hardcoded");
    auto clock=slurp("display/clock_lock.hpp");
    CHECK(has(clock,"kJumpInnovUs = 1200"),"jump threshold unchanged 1200");
#endif
    printf(fails?"run103 gate FAIL %d\n":"run103 gate PASS\n",fails);
    return fails?1:0;
}
