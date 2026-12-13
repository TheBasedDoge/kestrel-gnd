// Run 92: slack tightening walk deleted. Constant 6 ms level,
// safety loosening only, clean seconds earn nothing.
#include "display/slack_floor.hpp"
#include <cstdio>
namespace { int failures=0;
#define CHECK(c,...) do{if(!(c)){++failures;std::printf("FAIL %d: ",__LINE__);std::printf(__VA_ARGS__);std::printf("\n");}}while(0)
using display::SlackFloor; using Action=SlackFloor::Action;
SlackFloor::Tick tick(double floor_us=4000){SlackFloor::Tick t;t.median_us=9000;t.p01_us=7000;t.floor_us=floor_us;return t;}
}
int main(){
 SlackFloor sf;
 CHECK(sf.level_us()==6000,"level %.0f not constant 6000",sf.level_us());
 for(int i=0;i<10000;++i){auto e=sf.tick(tick());CHECK(e.action!=Action::SteppedDown,"tightening reachable");CHECK(sf.level_us()==6000,"level moved %.0f",sf.level_us());if(failures>3)break;}
 {auto t=tick();t.late_flips=5;sf.tick(t);CHECK(sf.level_us()==6000,"late flip level %.0f",sf.level_us());}
 sf.suspended(2000); CHECK(sf.level_us()==6000,"suspended level %.0f",sf.level_us());
 sf.fresh_start(); CHECK(sf.level_us()==6000,"fresh level %.0f",sf.level_us());
 sf.raise_to(6000); CHECK(sf.level_us()==6000,"raise level %.0f",sf.level_us());
 std::printf(failures?"slack_floor_test FAILED %d\n":"slack_floor_test ok\n",failures);
 return failures?1:0;
}
