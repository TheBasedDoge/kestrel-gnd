// Which unit is on the link, and whether it heard its handshake: the goggles'
// whole radio link (kg_radio) on a stand-in radio, through a start, a drop in
// the middle of a handshake, frames the radio refuses and a change of units.
#include "fake_bb.hpp"
#include "radio/ar8030_link.hpp"
#include "radio/ar8030_policy.hpp"
#include "radio/model.hpp"
#include "radio/settings.hpp"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

namespace {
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
    explicit Goggles(bool known) {
        char d[] = "/tmp/kestrel-reconnect-XXXXXX";
        check(mkdtemp(d), "a directory");
        dir = d;
        log = dir + "/log";
        check(freopen(log.c_str(), "w", stdout), "the log");
        setvbuf(stdout, nullptr, _IOLBF, 0);
        { std::ofstream f(dir + "/peer"); f << "A1:B2:C3:D4\n11:22:33:44\n"; }
        {
            std::lock_guard<std::mutex> g(fake_bb.m);
            fake_bb.commands.clear();
            fake_bb.requests.clear();
            fake_bb.rx.clear();
            fake_bb.on_command = nullptr;
        }
        fake_bb.state = 0; fake_bb.unit = 0; fake_bb.opens = 0; fake_bb.kestrel = true;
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
        c.native_sdio = true;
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
    std::string text() const { std::ifstream f(log); std::stringstream s; s << f.rdbuf(); return s.str(); }
    bool said(const char* what) const { return text().find(what) != std::string::npos; }
    ~Goggles() {
        stop = true;
        if (run.joinable()) run.join();
        fflush(stdout);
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
    check(within(3, [&] {
        const gnd::RadioState s = g.model->radio().state();
        return s.linked_peer == 0x11223344u && s.linked_other && s.paired_count == 2; }), "the menu's side knows it too");
}

// A radio that does not say who it is on: Open8030's placeholder.
void unnamed_unit_at_a_start() {
    Goggles g(true);
    fake_bb.kestrel = false;
    peer(0x66, 0, 0, 0);
    link_at_second_frame();
    g.start();
    check(within(10, [] { return whole_handshake(1); }), "the handshake goes");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    check(early_asks(1) == 0, "nothing early on a guess");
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

int main() {
    const int out = dup(1);
    int bad = 0;
    const struct { const char* name; void (*f)(); } all[] = {
        {"known unit at a start", known_unit_at_a_start}, {"another unit at a start", another_unit_at_a_start},
        {"unnamed unit at a start", unnamed_unit_at_a_start}, {"drop in a handshake", drop_in_a_handshake},
        {"settings of the unit before", settings_of_the_unit_before}};
    for (const auto& t : all) {
        try {
            t.f();
        } catch (const std::exception& e) {
            dprintf(out, "reconnect_test: %s: %s\n", t.name, e.what());
            bad++;
        }
    }
    if (!bad) dprintf(out, "reconnect_test: ok\n");
    return bad != 0;
}
