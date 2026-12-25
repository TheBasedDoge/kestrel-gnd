// Which unit is on the link, and whether it heard its handshake: the goggles'
// whole radio link (kg_radio) on a stand-in radio, through a start, a drop in
// the middle of a handshake, frames the radio refuses and a change of units.
#include "fake_bb.hpp"
#include "radio/ar8030_link.hpp"
#include "radio/ar8030_policy.hpp"
#include "radio/model.hpp"
#include "radio/settings.hpp"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

namespace {
constexpr uint8_t kIntraRefresh = 0x02;   // of the header's feature bits
void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }
template <class F> bool within(double s, F ok) {
    for (const uint64_t end = FakeBb::ms() + (uint64_t)(s * 1000); !ok();) {
        if (FakeBb::ms() > end) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
}
struct NoVideo final : Vdec {
    void feed_packet_to_decoder(void*, int, int64_t, uint64_t, uint8_t, uint32_t, uint32_t, bool) override {}
    void run_frame() override {}
    void cleanup() override {}
};

// Heard on one link, from first to last: stock's ten frames (radio/ar8030_handshake.h),
// both video configs and both powers among them.
bool whole_handshake(int unit, uint64_t since = 0) {
    int config = 0, power = 0, all = 0;
    for (const auto& c : fake_bb.sent(-1, since)) {
        if (c.state != 2 || c.unit != unit || c.seq >= 0x40) continue;
        config += c.cmd == sky::CMD_SET_CONFIG;
        power += c.cmd == sky::CMD_SET_BB_PWR;
        all++;
    }
    return config >= 2 && power >= 2 && all >= 10;
}
// Frames only kestrel-air can take between the handshake's: their own count, 0x40 on.
int early_asks(int unit) {
    int n = 0;
    for (const auto& c : fake_bb.sent(-1)) n += c.unit == unit && c.state == 2 && c.seq >= 0x40 && c.seq < 0x60;
    return n;
}
void peer(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
    std::lock_guard<std::mutex> g(fake_bb.m);
    const uint8_t p[4] = {a, b, c, d};
    memcpy(fake_bb.peer, p, 4);
}

// One run of the link, on a radio and a pairing file of its own.
struct Goggles {
    std::string dir, log;
    Settings settings;
    std::unique_ptr<radio::Model> model;
    std::unique_ptr<Ar8030Link> link;
    std::atomic<bool> stop{false};
    VideoCodec codec = VideoCodec::H265;
    std::thread run;

    // known: the first unit was kestrel-air when it was last seen, in 4 strips.
    // ap_index: not 0, a goggle with stock's pairing list (there is none here).
    explicit Goggles(bool known, const char* paired = "A1:B2:C3:D4\n11:22:33:44\n", int ap_index = 0) {
        char d[] = "/tmp/kestrel-reconnect-XXXXXX";
        check(mkdtemp(d), "a directory");
        dir = d;
        log = dir + "/log";
        check(freopen(log.c_str(), "w", stdout), "the log");
        setvbuf(stdout, nullptr, _IOLBF, 0);
        { std::ofstream f(dir + "/peer"); f << paired; }
        {
            std::lock_guard<std::mutex> g(fake_bb.m);
            fake_bb.commands.clear();
            fake_bb.requests.clear();
            fake_bb.rx.clear();
            fake_bb.on_command = nullptr;
            fake_bb.on_video = nullptr;
        }
        fake_bb.state = 0; fake_bb.unit = 0; fake_bb.opens = 0; fake_bb.kestrel = true; fake_bb.says = true;
        peer(0xA1, 0xB2, 0xC3, 0xD4);
        settings.load(dir + "/settings");
        settings.set(radio::setting::ar8030_last_peer, (int)0xA1B2C3D4u);
        if (known) {
            settings.set(radio::setting::air_features("sky_A1B2C3D4"), 0x100);
            settings.set(radio::setting::air_strips("sky_A1B2C3D4"), 4);
        }
        model = std::make_unique<radio::Model>(settings);
        Ar8030Config c;                       // as app/ascent_main.cpp has it
        c.uplink = gnd::uplink_load();
        c.native_sdio = ap_index == 0;
        c.ap_index = ap_index;
        c.pairing_file = dir + "/peer";
        c.radio_fw = 1;
        c.replay_stock_rf = 0;
        c.strips = 4;
        ar8030_load_policy(c, settings, 40);
        link = std::make_unique<Ar8030Link>(*model, c, settings, codec, std::make_shared<NoVideo>(), &stop);
        link->set_strips([](std::function<void(std::shared_ptr<DecodedUnit>)>, std::atomic<bool>*) { return std::unique_ptr<Vdec>(); },
                         [] { return std::unique_ptr<hal::StripJoiner>(); });
    }
    void start() { run = std::thread([this] { link->run(); }); }
    void end() { stop = true; if (run.joinable()) run.join(); fflush(stdout); }
    int runs(const char* unit) { return settings.get(radio::setting::air_features(unit)); }
    std::string text() const { std::ifstream f(log); std::stringstream s; s << f.rdbuf(); return s.str(); }
    bool said(const char* what) const { return text().find(what) != std::string::npos; }
    ~Goggles() {
        end();
        link.reset();
        if (std::uncaught_exceptions()) return;            // the log stays to be read
        std::error_code e;
        std::filesystem::remove_all(dir, e);
    }
};

// The link comes up as the second frame of the connect's handshake goes.
void link_at_second_frame() {
    auto n = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_command = [n](const FakeBb::Command&) { if (++*n == 2) fake_bb.link(2); };
}

void known_unit_at_a_start() {
    Goggles g(true);
    link_at_second_frame();
    g.start();
    check(within(10, [] { return early_asks(1) >= 2; }), "a known kestrel-air is asked for strips and a keyframe at once");
    for (const auto& c : fake_bb.sent(-1)) check(c.seq < 0x40 || c.state == 2, "and not before there is a link to carry it");
    check(within(5, [&] { return g.said("LINKED TO A1:B2:C3:D4, the unit linked last (2 paired)"); }), "the unit is named");
    check(within(5, [] { return whole_handshake(1); }), "its handshake is whole on the one link");
    check(!g.said("DID NOT TAKE") && !g.said("did not all get there"), "nothing amiss");
    g.end();
    int strips = 0;
    for (const auto& c : fake_bb.sent(sky::CMD_KA_STRIPS)) {
        if (c.seq < 0x40 || c.seq >= 0x60) continue;
        strips++;
        check(g.link->echo_has_send(c.seq, c.cmd), "what the air unit echoes of the strips ask has a send to go with");
    }
    check(strips > 0, "the strips were asked for");
}

// The key in hand is the kestrel-air's; what answers is another unit, a stock one.
void another_unit_at_a_start() {
    Goggles g(true);
    fake_bb.kestrel = false;
    peer(0x11, 0x22, 0x33, 0x44);
    link_at_second_frame();
    g.start();
    check(within(12, [&] { return g.said("LINKED TO 11:22:33:44, NOT THE UNIT LINKED LAST (2 paired)"); }), "another unit is said to be one");
    check(within(5, [] { return whole_handshake(1); }), "it gets a handshake of its own");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    check(early_asks(1) == 0, "and nothing between its frames that stock would trip over");
    check(g.runs("sky_11223344") == 0, "it is not on record as a kestrel-air");
    check(within(3, [&] {
        const gnd::RadioState s = g.model->radio().state();
        return s.linked_peer == 0x11223344u && s.linked_other && s.paired_count == 2; }), "the menu's side knows it too");
}

// The camera and the power in the frames one unit heard.
struct Heard { std::set<int> sat, power; int frames = 0; };
Heard heard(int unit, uint64_t since = 0) {
    Heard h;
    for (const auto& c : fake_bb.sent(-1, since)) {
        if (c.state != 2 || c.unit != unit) continue;
        h.frames++;
        sky::SkyConfig k;
        if (c.cmd == sky::CMD_SET_CONFIG && sky::read_config_payload(c.payload.data(), c.payload.size(), &k)) h.sat.insert(k.saturation);
        if (c.cmd == sky::CMD_SET_BB_PWR) h.power.insert(c.payload[0] | c.payload[1] << 8);
    }
    return h;
}
// The first unit's own: a camera and a power no other has.
void own_settings(Goggles& g, const char* unit, int sat, int mw) {
    g.settings.set(radio::setting::air_camera(unit, "sat"), sat);
    g.settings.set(radio::setting::air_tx_power_mw(unit, 0), mw);
    g.settings.set(radio::setting::air_prj(unit), 7);
}

// The radio does not say which it is on (Open8030's placeholder), and one unit is
// paired: it is that one.
void unnamed_and_one_paired() {
    Goggles g(false, "A1:B2:C3:D4\n");
    own_settings(g, "sky_A1B2C3D4", 9, 500);
    peer(0x66, 0, 0, 0);
    link_at_second_frame();
    g.start();
    check(within(10, [] { return whole_handshake(1); }), "the handshake goes");
    check(within(3, [&] { return g.said("LINKED TO A1:B2:C3:D4"); }), "the one there is");
    check(heard(1).sat == std::set<int>{9}, "on its own settings");
}

// ...and more than one is: nobody's settings, and nothing learnt for anybody.
void unnamed_and_two_paired() {
    Goggles g(true);
    own_settings(g, "sky_A1B2C3D4", 9, 500);
    own_settings(g, "sky_11223344", 5, 316);
    g.settings.set(radio::setting::tx_power_mw, 25);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    g.model->camera().set(air::CameraField::SAT, 7);       // under the guess: the unit linked last
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    peer(0x66, 0, 0, 0);
    fake_bb.link(2);
    check(within(10, [] { return whole_handshake(1); }), "a handshake goes");
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    Heard h = heard(1);
    check(h.sat.size() == 1 && !h.sat.count(9) && !h.sat.count(5), "with no unit's camera");
    check(h.power == std::set<int>{25}, "nor its power: the goggles' own");
    check(early_asks(1) == 0, "nothing early on a guess");
    for (const auto& c : fake_bb.sent(sky::CMD_SET_SAT)) check(c.unit != 1, "nor what was picked for the last one");
    check(g.said("THE RADIO DOES NOT NAME (2 paired)"), "and the log says so");
    check(g.runs("sky_11223344") == 0 && g.runs("sky_A1B2C3D4") == 0x100, "what it runs is on nobody's record");
    // The radio says who it is after all: that unit's own handshake.
    peer(0x11, 0x22, 0x33, 0x44);
    const uint64_t named = FakeBb::ms();
    check(within(8, [&] { return g.said("the radio names the unit now"); }), "named late");
    check(within(5, [&] { return whole_handshake(1, named); }), "its own handshake then");
    h = heard(1, named);
    check(h.sat == std::set<int>{5}, "with its own camera");
    check(within(2, [&] { return g.runs("sky_11223344") == 0x100; }), "and its own record");
}

// A kestrel-air's last words are still queued when the link goes to a stock unit.
void last_words() {
    Goggles g(true);
    own_settings(g, "sky_A1B2C3D4", 9, 500);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    fake_bb.link(2);
    check(within(8, [] { return whole_handshake(1); }), "the kestrel-air");
    check(within(3, [&] { return g.link->air_is_kestrel(); }), "said to be one");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    fake_bb.says = false;                                  // the stock unit is quiet: nothing to put it right
    const uint64_t at = FakeBb::ms();
    fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44});
    check(within(8, [&] { return whole_handshake(2, at); }), "the stock unit's handshake");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    check(!g.link->air_is_kestrel(), "it is not taken for a kestrel-air");
    check(g.runs("sky_11223344") == 0, "nor put on record as one");
    check(early_asks(2) == 0, "nor asked what stock trips over");
    check(!heard(2).sat.count(9), "nor given the other's camera");
}

// The same in the middle of a known kestrel-air's handshake, between two pictures
// its pauses read.
void other_unit_in_a_handshake() {
    Goggles g(true);
    own_settings(g, "sky_A1B2C3D4", 9, 500);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    auto n = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_command = [n](const FakeBb::Command& c) {
        if (c.state != 2 || c.seq >= 0x40 || ++*n != 3) return;
        fake_bb.says = false;
        fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44});
    };
    fake_bb.link(2);
    check(within(9, [] { return whole_handshake(2); }), "the stock unit's handshake");
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    check(early_asks(2) == 0, "nothing between its frames that stock would trip over");
    check(g.runs("sky_11223344") == 0, "not on record as a kestrel-air");
    // (The frame that was on its way as the link went is the one it may have heard.)
    int sat = 0, others = 0;
    bool first = true;
    for (const auto& c : fake_bb.sent(-1)) {
        if (c.unit != 2 || c.state != 2) continue;
        if (first) { first = false; if (c.seq != 1) continue; }
        sky::SkyConfig k;
        if (c.cmd == sky::CMD_SET_CONFIG && sky::read_config_payload(c.payload.data(), c.payload.size(), &k)) sat += k.saturation == 9;
        others += c.seq > 0x0A && c.seq < 0x40;
    }
    check(sat == 0, "none of the rest of the first one's");
}

// ...and between a pause's look at the link and the picture it was reading: the one
// that has it ask for a keyframe (a kestrel-air on intra refresh, live by now).
void other_unit_in_a_pause() {
    Goggles g(true);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    std::atomic<int> shown{0};
    fake_bb.on_video = [&shown] {
        if (++shown != 5) return;                 // four at the camera's pace make it live
        fake_bb.link(0);
        fake_bb.kestrel = false;
        peer(0x11, 0x22, 0x33, 0x44);
        fake_bb.link(2);
    };
    fake_bb.link(2);
    check(within(5, [] { return early_asks(1) >= 2; }), "the handshake of the known one, its early asks with it");
    for (int i = 0; i < 5; i++) {
        std::vector<uint8_t> p = FakeBb::header(true, (uint16_t)(100 + i), kIntraRefresh);
        const uint8_t slice[] = {0, 0, 0, 1, 0x02, 0x01, 0xD0, 0x11, 0x22, 0x33, 0x44, 0x55};
        p.insert(p.end(), slice, slice + sizeof slice);
        fake_bb.to_goggles(3, p);
        std::this_thread::sleep_for(std::chrono::milliseconds(17));
    }
    check(within(9, [] { return whole_handshake(2); }), "the stock unit's handshake");
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    check(shown >= 5 && early_asks(2) == 0, "the keyframe is not asked of the other one");
}

// What a unit says before the radio has said which it is goes on no other's record.
void heard_before_it_is_named() {
    Goggles g(false);
    peer(0x11, 0x22, 0x33, 0x44);
    auto n = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_command = [n](const FakeBb::Command&) {
        if (++*n != 2) return;
        fake_bb.link(2);
        for (int i = 0; i < 3; i++) fake_bb.to_goggles(3, FakeBb::header(true, (uint16_t)(100 + i), kIntraRefresh));
    };
    fake_bb.says = false;
    g.start();
    check(within(10, [&] { return g.said("the handshake is sky_A1B2C3D4's, and sky_11223344 is on the link"); }), "the frames for another stop");
    check(g.said("the air unit is kestrel-air"), "(it has said what it is by then)");
    check(within(5, [] { return whole_handshake(1); }), "its own go");
    fake_bb.says = true;
    check(within(3, [&] { return g.runs("sky_11223344") == 0x100; }), "it is on its own record");
    check(g.runs("sky_A1B2C3D4") == 0, "and not on the other's");
}

// One unit asked for by its number, and there is none of that number.
void no_such_unit() {
    Goggles g(false, "", 3);
    g.start();
    check(within(8, [&] { return g.said("NO UNIT TO LINK WITH (--ar8030-ap-index 3)"); }), "said loudly");
    check(within(3, [] { return fake_bb.asked(BB_SET_CANDIDATES, -1) > 0; }), "the radio's list is emptied");
    check(fake_bb.asked(BB_SET_AP_MAC, 0) > 0, "and the name it had");
    check(g.said("BB_SET_CANDIDATES(0 paired units"), "of every unit");
}

void drop_in_a_handshake() {
    Goggles g(false);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "the connect's handshake, into the air");
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    // Linked now; down and up again as the first video config of the link-up's
    // handshake goes, faster than anything looks at the link.
    auto once = std::make_shared<std::atomic<bool>>(false);
    fake_bb.on_command = [once](const FakeBb::Command& c) {
        if (c.cmd == sky::CMD_SET_CONFIG && c.state == 2 && !once->exchange(true)) { fake_bb.link(0); fake_bb.link(2); }
    };
    fake_bb.link(2);
    check(within(5, [&] { return once->load(); }), "the drop");
    check(within(8, [] { return whole_handshake(2); }), "the whole handshake again on the link that is up");

    // Frames the radio does not take: all of it again.
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    auto refused = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_command = [refused](const FakeBb::Command& c) {
        if (refused->load() == 0 && c.cmd == sky::CMD_SET_BB_PWR && c.state == 2 && c.seq == 1) { ++*refused; fake_bb.refuse_next = true; }
    };
    fake_bb.link(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    fake_bb.link(2);
    check(within(8, [&] { return g.said("the handshake did not all get there (link up, 1 frames not taken) - again (1/3)"); }), "a refused frame is seen");
    const uint64_t again = FakeBb::ms();
    check(within(6, [&] { return whole_handshake(3, again); }), "and all of it sent again");
}

void settings_of_the_unit_before() {
    Goggles g(false);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    fake_bb.link(2);
    check(within(8, [] { return whole_handshake(1); }), "the first unit");
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    fake_bb.link(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    // Picked with no link, under the first unit's name; then the other one answers.
    g.model->camera().set(air::CameraField::SAT, 7);
    g.model->camera().set(air::CameraField::CONTRAST, 9);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    peer(0x11, 0x22, 0x33, 0x44);
    fake_bb.link(2);
    check(within(8, [] { return whole_handshake(2); }), "the second unit");
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    for (const auto& c : fake_bb.sent(-1))
        check(c.unit != 2 || (c.cmd != sky::CMD_SET_SAT && c.cmd != sky::CMD_SET_CONTRAST), "it is not given the first one's");
    check(g.said("settings still queued for the unit before - dropped"), "and the log says they went");
}
}  // namespace

// With a name: that case only.
int main(int argc, char** argv) {
    const int out = dup(1);
    int bad = 0, ran = 0;
    const struct { const char* name; void (*f)(); } all[] = {
        {"known unit at a start", known_unit_at_a_start}, {"another unit at a start", another_unit_at_a_start},
        {"unnamed, one paired", unnamed_and_one_paired},
        {"unnamed, two paired", unnamed_and_two_paired}, {"the last words of the unit before", last_words},
        {"another unit in a handshake", other_unit_in_a_handshake}, {"another unit in a pause", other_unit_in_a_pause},
        {"heard before it is named", heard_before_it_is_named}, {"no such unit", no_such_unit},
        {"drop in a handshake", drop_in_a_handshake},
        {"settings of the unit before", settings_of_the_unit_before}};
    for (const auto& t : all) {
        if (argc > 1 && std::string(argv[1]) != t.name) continue;
        ran++;
        try {
            t.f();
        } catch (const std::exception& e) {
            dprintf(out, "reconnect_test: %s: %s\n", t.name, e.what());
            bad++;
        }
    }
    if (!bad && ran) dprintf(out, "reconnect_test: ok\n");
    return bad || !ran;
}
