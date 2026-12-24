#include "radio/native_pairing.hpp"
#include "radio/link_recovery.hpp"
#include "base/settings.hpp"
#include <filesystem>
#include <stdexcept>
int main() {
    auto check=[](bool ok){if(!ok)throw std::runtime_error("native pairing persistence failed");};
    char dir[]="/tmp/kestrel-pairing-XXXXXX";
    check(mkdtemp(dir)); const std::string path=std::string(dir)+"/peer";
    check(!radio::load_native_peer(path));
    const radio::Peer first{0xe5,0x12,0xa8,0xea},second{0x01,0x02,0x03,0x04};
    check(radio::save_native_peer(path,first)); check(radio::load_native_peer(path)==first);
    check(radio::save_native_peer(path,second)); check(radio::load_native_peer(path)==second);
    check(!radio::save_native_peer(path,{})); check(radio::load_native_peer(path)==second);
    check(!radio::save_native_peer(std::string(dir)+"/missing/peer",first));
    // Every unit paired is kept, the last linked first; the old one-line file
    // is a list of one.
    check((radio::load_native_peers(path)==radio::Peers{second,first}));
    check(radio::save_native_peer(path,first));
    check((radio::load_native_peers(path)==radio::Peers{first,second}));
    for (uint8_t i=1;i<=10;i++) check(radio::save_native_peer(path,radio::Peer{0x10,0,0,i}));
    check(radio::load_native_peers(path).size()==radio::kMaxPeers);
    // The search: the last linked first and every other turn, the others between.
    {
        std::vector<size_t> four, two, one;
        for (size_t s=0;s<9;s++) { four.push_back(radio::search_peer(s,4)); two.push_back(radio::search_peer(s,2)); one.push_back(radio::search_peer(s,1)); }
        check((four==std::vector<size_t>{0,1,0,2,0,3,0,1,0}));
        check((two==std::vector<size_t>{0,1,0,1,0,1,0,1,0}));
        check((one==std::vector<size_t>(9,0)));
        check(radio::search_window_ms(0)==8000 && radio::search_window_ms(1)==4000 && radio::search_window_ms(2)==8000 && radio::search_window_ms(3)==4000);
        // Turns only with the list refused, and more than one unit to turn between.
        check(!radio::search_by_turns(5,0) && radio::search_by_turns(5,-11) && radio::search_by_turns(2,1));
        check(!radio::search_by_turns(1,-11) && !radio::search_by_turns(0,1));
    }
    // Stock's list (the VRX Pro): the last linked first, or the --ap-index one;
    // invalid entries and repeats dropped.
    {
        const radio::Peer a{0xE5,0xD1,0xC7,0x8E}, b{0xE6,0xA4,0x73,0x9A}, c{0x01,0x02,0x03,0x04}, ff{255,255,255,255};
        const radio::Peers stock{a, ff, b, a, c};
        check((radio::stock_peer_order(stock, 0, 0)==radio::Peers{a,b,c}));
        check((radio::stock_peer_order(stock, 0xE6A4739Au, 0)==radio::Peers{b,a,c}));
        check((radio::stock_peer_order(stock, 0x0A0B0C0Du, 0)==radio::Peers{a,b,c}));
        check((radio::stock_peer_order(stock, 0xE6A4739Au, 4)==radio::Peers{c,a,b}));
        check((radio::stock_peer_order(stock, 0, 1)==radio::Peers{a,b,c}));   // index 1 is invalid
        check((radio::stock_peer_order(stock, 0, 9)==radio::Peers{a,b,c}));
        check((radio::stock_peer_order(stock, 0xE6A4739Au, -1)==radio::Peers{a,b,c}));
        check(radio::stock_peer_order({ff}, 0, 0).empty());
        radio::Peers many;   // stock keeps up to 100: none cut
        for (uint8_t i=1;i<=20;i++) many.push_back({0x20,0,0,i});
        const auto m=radio::stock_peer_order(many, 0x20000011u, 0);
        check(m.size()==20 && m[0]==(radio::Peer{0x20,0,0,0x11}) && m[1]==(radio::Peer{0x20,0,0,1}));
    }
    check(radio::lost_reopen_ms(true)==40000 && radio::lost_reopen_ms(false)==12000);
    check(radio::load_native_peer(path)==(radio::Peer{0x10,0,0,10}));
    { FILE* f=fopen(path.c_str(),"w"); check(f); fputs("E5:D1:C7:8E\nnot a mac\nE6:A4:73:9A\nE5:D1:C7:8E\n",f); fclose(f); }
    check((radio::load_native_peers(path)==radio::Peers{{0xE5,0xD1,0xC7,0x8E},{0xE6,0xA4,0x73,0x9A}}));
    // Units a receiver.conf has settings for, once each, in file order.
    check((radio::peers_in_settings("ar8030_last_peer: 1\nsky_E5D1C78E_air: 491\nsky_E5D1C78E_ev: 0\n"
                                    "sky_E6A4739A_air: 491\nxsky_01020304_a: 1\nsky_FFFFFFFF_air: 1\n")
           ==radio::Peers{{0xE5,0xD1,0xC7,0x8E},{0xE6,0xA4,0x73,0x9A}}));
    check(radio::save_native_peers(path,{second}));
    for(const auto* bad:{"FF:FF:FF:FF", "00:00:00:00", "01:02:03", "01:02:03:04junk"}) {
        FILE* f=fopen(path.c_str(),"w"); check(f); fputs(bad,f); fclose(f);
        check(!radio::load_native_peer(path));
    }
    const std::string conf=std::string(dir)+"/receiver.conf";
    const Setting<int> mode{"screen_height",1080};
    {
        Settings settings; settings.load(conf); settings.set(mode,720); settings.flush();
        Settings restored; restored.load(conf); check(restored.get(mode)==720);
        // A failed replacement must leave the last complete configuration intact.
        std::filesystem::create_directory(conf+".tmp");
        settings.set(mode,1080); settings.flush();
        Settings intact; intact.load(conf); check(intact.get(mode)==720);
        std::filesystem::remove(conf+".tmp");
    }
    std::filesystem::remove_all(dir);
}
