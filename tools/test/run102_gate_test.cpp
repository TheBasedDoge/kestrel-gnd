// Run102 delivery gate: Link Fallback sustained-margin step-down,
// BUFFER/sequential deletion, overlap menu, pacing1s, byte-cap labels.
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
    // Sustained margin: clean delivery, margin 1.5dB -> R1 after 2s+inhibit
    link_fallback::Ladder lad; lad.set_mode(link_fallback::Mode::Auto,0);
    link_fallback::Sample s; s.valid=true; s.d_known=60; s.d_resent=0; s.d_stall=0; s.fec_valid=true; s.fec_error=0.01; s.margin_valid=true; s.margin_db=10;
    // walk up to R0-ish: tick clean long
    for(uint64_t t=100;t<=40000;t+=100) lad.tick(s,true,t);
    int rung_clean=lad.rung();
    CHECK(rung_clean==0,"clean margin walks to R0");
    s.margin_db=1.5;
    link_fallback::Ladder::Event e;
    for(uint64_t t=40100;t<=50000;t+=100){ e=lad.tick(s,true,t); if(e.changed) break; }
    CHECK(lad.rung()>=1,"sustained margin<2dB steps down to R1+");
    CHECK(std::string(e.why)=="sustained low margin","margin step labelled");
#ifdef KESTREL_SOURCE_DIR
    auto main_cpp=slurp("app/ascent_main.cpp");
    CHECK(!has(main_cpp,"BufferRecorder"),"BUFFER recorder deleted from ascent_main");
    CHECK(has(main_cpp,"BUFFER deleted run102"),"stored BUFFER migration loud");
    auto exp=slurp("app/ascent_export.cpp");
    CHECK(!has(exp,"sequential-strip"),"sequential combine deleted");
    auto rc=slurp("hud/lvgl/receiver_controls.cpp");
    CHECK(has(rc,"Strip Overlap"),"overlap menu row present");
    CHECK(has(rc,"LOCK R0"),"Link Fallback lock label");
    auto scr=slurp("display/ar9311_screen.cpp");
    CHECK(has(scr,"pacing1s"),"pacing1s log present");
    CHECK(has(scr,"link fallback tier"),"lock inform log present");
    auto enc=slurp("system/air/encoder.hpp");
    CHECK(has(enc,"SOFT")&&has(enc,"HARD"),"byte cap SOFT/HARD labels");
#endif
    printf(fails?"run102 gate FAIL %d\n":"run102 gate PASS\n",fails);
    return fails?1:0;
}
