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
    bus::Waker fc_wake;
    std::unique_ptr<radio::Model> model;
    std::unique_ptr<Ar8030Link> link;
    std::atomic<bool> stop{false};
    VideoCodec codec = VideoCodec::H265;
    std::thread run;

    // known: the first unit was kestrel-air when it was last seen, in 4 strips.
    // ap_index: only that one of the paired.
    // native: this receiver's own pairing file (else: a VRX Pro, on stock's).
    explicit Goggles(bool known, const char* paired = "A1:B2:C3:D4\n11:22:33:44\n", int ap_index = 0, bool native = true) {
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
            fake_bb.on_status = nullptr;
        }
        fake_bb.state = 0; fake_bb.unit = 0; fake_bb.opens = 0; fake_bb.kestrel = true; fake_bb.says = true;
        fake_bb.events_on = true; fake_bb.slow_ms = 0; fake_bb.live_until = 0; fake_bb.big_left = 0; fake_bb.found = false; fake_bb.acks = true; fake_bb.no_ack = -1;
        { std::lock_guard<std::mutex> g(fake_bb.m); fake_bb.told_now.reset(); fake_bb.was_state = 2; fake_bb.no_status = 0; }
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
        c.native_sdio = native;
        c.ap_index = ap_index;
        c.pairing_file = dir + "/peer";
        c.radio_fw = 1;
        c.replay_stock_rf = 0;
        c.strips = 4;
        ar8030_load_policy(c, settings, 40);
        model->fc().watch(&fc_wake);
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
    check(within(2, [&] {
        const gnd::RadioState s = g.model->radio().state();
        return s.linked_unnamed && s.linked_peer == 0 && s.paired_count == 2; }), "and the pilot is told");
    check(g.runs("sky_11223344") == 0 && g.runs("sky_A1B2C3D4") == 0x100, "what it runs is on nobody's record");
    // The radio says who it is after all: that unit's own handshake.
    peer(0x11, 0x22, 0x33, 0x44);
    const uint64_t named = FakeBb::ms();
    check(within(8, [&] { return g.said("the radio names the unit now"); }), "named late");
    check(within(5, [&] { return whole_handshake(1, named); }), "its own handshake then");
    h = heard(1, named);
    check(h.sat == std::set<int>{5}, "with its own camera");
    check(within(2, [&] { return g.runs("sky_11223344") == 0x100; }), "and its own record");
    check(within(2, [&] {
        const gnd::RadioState s = g.model->radio().state();
        return !s.linked_unnamed && s.linked_peer == 0x11223344u; }), "and the pilot is told that too");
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

// A kestrel-air on the link, all of it said and done; then a stock unit that does
// not say what it is.
void kestrel_first(Goggles& g) {
    own_settings(g, "sky_A1B2C3D4", 9, 500);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    fake_bb.link(2);
    check(within(8, [] { return whole_handshake(1); }), "the kestrel-air");
    check(within(3, [&] { return g.link->air_is_kestrel(); }), "said to be one");
    // ...and its settings after that, until nothing more is sent (an ack waited for
    // reads the control socket too).
    check(within(15, [] { return fake_bb.sent(-1, FakeBb::ms() - 1200).empty(); }), "all of it said and done");
    fake_bb.says = false;
    // (Something on the video, or it is taken for silent and the handshake goes again.)
    fake_bb.to_goggles(3, FakeBb::header(true, 40));
    for (air::FcChunk c; g.model->fc().take(c);) {}
}
// The flight controller's words, as its reader gets them.
std::string fc_words(Goggles& g) {
    std::string s;
    for (air::FcChunk c; g.model->fc().take(c);) s.append((const char*)c.b, c.n);
    return s;
}
void stock_now(Goggles& g, int unit, uint64_t at) {
    check(within(12, [&] { return whole_handshake(unit, at); }), "the stock unit's handshake");
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));   // (what is left is read after it)
    check(!g.link->air_is_kestrel(), "it is not taken for a kestrel-air");
    check(g.runs("sky_11223344") == 0, "nor put on record as one");
    check(g.runs("sky_A1B2C3D4") == 0x100, "the other's record stays");
    check(early_asks(unit) == 0, "nor asked what stock trips over");
    check(!heard(unit).sat.count(9), "nor given the other's camera");
}

// ...with the new link's video already coming in, more of it than can be read: the
// control socket, with those last words, is emptied all the same.
void last_words_under_live_video() {
    Goggles g(true);
    kestrel_first(g);
    const uint64_t at = FakeBb::ms();
    fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44}, 400);
    stock_now(g, 2, at);
    check(g.said("THE OLD LINK'S video IS NOT ALL OUT"), "the log says what was left");
}

// ...and where the control socket itself takes longer than the loop can wait: what
// is still to come out is nobody's.
void last_words_read_slowly() {
    Goggles g(true);
    kestrel_first(g);
    fake_bb.slow_ms = 10;                                  // 40 of them: 0.4 s
    const uint64_t at = FakeBb::ms();
    fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44});
    fake_bb.no_ack = sky::CMD_SET_SAT;                     // (an ack of it from here on is the other one's)
    check(within(3, [&] { return g.said("THE OLD LINK'S control IS NOT ALL OUT"); }), "said loudly");
    check(within(5, [&] { return g.said("LINKED TO 11:22:33:44"); }), "the stock unit is read");
    g.model->camera().set(air::CameraField::SAT, 3);       // sent while the old one's acks still come out
    stock_now(g, 2, at);
    check(within(5, [&] { return !fake_bb.sent(sky::CMD_SET_SAT, at).empty(); }), "it is asked for a setting");
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    char ack[64];
    snprintf(ack, sizeof ack, "sky ack cmd=0x%02X", sky::CMD_SET_SAT);
    check(!g.said(ack), "and the old one's ack is not taken for its");
    check(fc_words(g).find("OLDFC") == std::string::npos, "nor the old one's flight controller for its");
}

// ...and more of it than its queue can hold: that is said, and the flush goes on to
// the end of it.
void last_words_without_end() {
    Goggles g(true);
    kestrel_first(g);
    const uint64_t at = FakeBb::ms();
    fake_bb.big_left = 5 << 20;
    fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44});
    check(within(4, [&] { return g.said("THE OLD LINK'S video IS NOT EMPTY AFTER 2097152 bytes"); }), "said loudly");
    stock_now(g, 2, at);                                   // (the old one's pictures are behind all that)
}

// The link goes from one unit to the other, and no event says so, between the end of
// the connect's handshake and the first time the link's state is asked for: what the
// first said meanwhile is kept for the link being taken up, and is not the second's.
void other_unit_before_the_first_poll() {
    Goggles g(true);
    own_settings(g, "sky_A1B2C3D4", 9, 500);
    // The first one's pictures come meanwhile: what it runs is learnt from them.
    auto n = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_command = [n](const FakeBb::Command&) {
        if (++*n == 2) fake_bb.link(2);
        if (*n > 4 && *n < 10) fake_bb.to_goggles(3, FakeBb::header(true, (uint16_t)(50 + *n)));
    };
    auto after = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_status = [after] {
        if (fake_bb.state != 2 || fake_bb.sent(sky::CMD_SET_CONFIG).size() < 2) return;
        if (fake_bb.sent(-1).back().seq != 9 && !*after) return;
        if (++*after != 2) return;                          // the first is the handshake's own last look
        fake_bb.says = false;
        fake_bb.events_on = false;
        fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44});
    };
    g.start();
    check(within(12, [&] { return *after >= 2; }), "the switch");
    const uint64_t at = FakeBb::ms() - 200;
    check(g.said("handshake went over a live link") && g.said("the air unit is kestrel-air"), "after the first one's handshake");
    stock_now(g, 2, at);
    check(fc_words(g).find("OLDFC") == std::string::npos, "nor given the other's flight controller");
}

// ...and before the first one was ever read: it speaks as the link comes up and is
// gone by the next frame, and the one that is on then is the one that was expected.
void other_unit_before_the_first_read() {
    Goggles g(false);
    peer(0x11, 0x22, 0x33, 0x44);
    auto n = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_command = [n](const FakeBb::Command&) {
        if (++*n != 2) return;
        fake_bb.link(2);
        fake_bb.says = false;
        fake_bb.events_on = false;
        fake_bb.last_words_then(false, {0xA1, 0xB2, 0xC3, 0xD4});
    };
    g.start();
    check(within(12, [&] { return g.said("LINKED TO A1:B2:C3:D4"); }), "the one expected is on");
    std::this_thread::sleep_for(std::chrono::milliseconds(2500));   // (all that is queued is read)
    check(!g.link->air_is_kestrel(), "it is not taken for a kestrel-air");
    check(g.runs("sky_A1B2C3D4") == 0, "nor put on record as one");
    check(early_asks(2) == 0, "nor asked what stock trips over");
    check(fc_words(g).find("OLDFC") == std::string::npos, "nor given the other's flight controller");
}

// A setting asked for, and the units switched as it goes, with no event: the other one
// takes it, and it is not put down as the first one's. (Whoever else asks who is on -
// the stats thread, now and then - hears of it later.)
void setting_after_a_switch_and_no_event() {
    Goggles g(true);
    kestrel_first(g);
    auto done = std::make_shared<std::atomic<bool>>(false);
    fake_bb.on_command = [done](const FakeBb::Command& c) {
        if (c.cmd != sky::CMD_SET_SAT || done->exchange(true)) return;
        fake_bb.events_on = false;
        fake_bb.link(0);
        fake_bb.kestrel = false;
        {
            std::lock_guard<std::mutex> g(fake_bb.m);
            memcpy(fake_bb.was, fake_bb.peer, 4);
            fake_bb.told_now = std::this_thread::get_id();
        }
        peer(0x11, 0x22, 0x33, 0x44);
        fake_bb.link(2);
    };
    g.model->camera().set(air::CameraField::SAT, 3);
    check(within(4, [&] { return g.said("CAMERA SETTINGS NOT STORED for sky_A1B2C3D4: sky_11223344 is on the link"); }), "the log says it is not kept");
    check(g.settings.get(radio::setting::air_camera("sky_A1B2C3D4", "sat")) == 9, "the first one's stays");
    check(within(4, [&] { return g.said("LINKED TO 11:22:33:44"); }), "the switch is seen by that, before the next look at the link");
    check(!g.said("ANOTHER UNIT THAN WAS READ"), "and not by a handshake that happened to go again");
    { std::lock_guard<std::mutex> l(fake_bb.m); fake_bb.told_now.reset(); }
    check(g.settings.get(radio::setting::air_camera("sky_A1B2C3D4", "sat")) == 9, "and still");
}

// From here on only the radio thread hears of what happens to the link: no events, and
// the stats thread is told what was.
void only_the_radio_thread_knows() {
    fake_bb.events_on = false;
    std::lock_guard<std::mutex> g(fake_bb.m);
    memcpy(fake_bb.was, fake_bb.peer, 4);
    fake_bb.was_state = fake_bb.state;
    fake_bb.told_now = std::this_thread::get_id();
}
void everyone_knows() { std::lock_guard<std::mutex> g(fake_bb.m); fake_bb.told_now.reset(); }

// ...and the first one is back before anyone saw the other. The radio thread asks who is
// on once, as the other has said or taken something; by the next time it asks, the first
// one is back. The other: named, without a name, gone again already, or the radio does
// not answer (it is asked three times over).
enum class Other { Named, Unnamed, Gone, NotAnswered };
void other_on(Other o) {
    only_the_radio_thread_knows();
    fake_bb.link(0);
    if (o == Other::Named) peer(0x11, 0x22, 0x33, 0x44); else peer(0x66, 0, 0, 0);
    fake_bb.link(2);
    if (o == Other::Gone) fake_bb.link(0);
    if (o == Other::NotAnswered) fake_bb.no_status = 3;
    auto asked = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_status = [asked] {
        if (*asked >= 2) return;
        { std::lock_guard<std::mutex> l(fake_bb.m); if (!fake_bb.told_now || *fake_bb.told_now != std::this_thread::get_id()) return; }
        if (++*asked != 2) return;
        fake_bb.link(0);
        peer(0xA1, 0xB2, 0xC3, 0xD4);
        fake_bb.link(2);
    };
}
std::string not_stored(const char* what, Other o) {
    return std::string(what) + " NOT STORED for sky_A1B2C3D4: " +
           (o == Other::Named ? "sky_11223344 is on the link" : o == Other::Unnamed ? "a unit without a name is on the link" :
            o == Other::Gone ? "nobody is on the link now" : "the radio does not answer who is on the link");
}

// What the other took is not written under the first one's key with the next setting of
// its own (every setting is, each time), nor is it what the menu shows.
void setting_of_one_in_between(Other o) {
    Goggles g(true);
    kestrel_first(g);
    auto done = std::make_shared<std::atomic<bool>>(false);
    fake_bb.on_command = [done, o](const FakeBb::Command& c) {
        if (c.cmd != sky::CMD_SET_SAT || done->exchange(true)) return;
        other_on(o);
        if (o == Other::Gone) fake_bb.to_goggles(2, FakeBb::ack(c.cmd, c.seq));   // its last word
    };
    std::atomic<bool> look{true}, shown{false};
    std::thread menu([&] { while (look) { if (g.model->camera().state().sat == 3) shown = true; std::this_thread::sleep_for(std::chrono::microseconds(100)); } });
    g.model->camera().set(air::CameraField::SAT, 3);
    const bool said = within(4, [&] { return g.said(not_stored("CAMERA SETTINGS", o).c_str()); });
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    look = false;
    menu.join();
    check(said, "what the other took is not stored");
    check(!shown && g.model->camera().state().sat == 9, "nor shown");
    g.model->camera().set(air::CameraField::CONTRAST, 4);
    const auto stored = [&](const char* k) { return g.settings.get(radio::setting::air_camera("sky_A1B2C3D4", k)); };
    check(within(15, [&] { return stored("contrast") == 4; }), "the first one's next setting is");
    check(stored("sat") == 9, "and the other's not with it");
}
void setting_of_another_in_between() { setting_of_one_in_between(Other::Named); }
void setting_of_one_unnamed_in_between() { setting_of_one_in_between(Other::Unnamed); }
void setting_of_one_gone_again() { setting_of_one_in_between(Other::Gone); }

// The same with what it runs: a stock unit's record, and a kestrel-air in between.
void record_of_one_in_between(Other o) {
    Goggles g(false);
    fake_bb.kestrel = false;
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    fake_bb.link(2);
    check(within(8, [] { return whole_handshake(1); }), "the stock unit");
    check(within(15, [] { return fake_bb.sent(-1, FakeBb::ms() - 1200).empty(); }), "all of it said and done");
    fake_bb.says = false;                                  // it says nothing more: nothing to put it right
    auto done = std::make_shared<std::atomic<bool>>(false);
    fake_bb.on_video = [done, o] { if (!done->exchange(true)) other_on(o); };
    for (int i = 0; i < 5; i++) fake_bb.to_goggles(3, FakeBb::header(true, (uint16_t)(100 + i)));
    check(within(4, [&] { return g.said(not_stored("WHAT IT RUNS", o).c_str()); }), "what the other runs is not stored");
    const uint64_t back = FakeBb::ms();
    check(within(12, [&] { return whole_handshake(3 + (o == Other::Gone), back - 200) || fake_bb.sent(-1, back).size() >= 10; }), "the first one gets a handshake");
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    check(g.runs("sky_A1B2C3D4") == 0, "and keeps its own record");
    check(!g.link->air_is_kestrel(), "and is not taken for the other");
}
void record_of_one_unnamed_in_between() { record_of_one_in_between(Other::Unnamed); }
void record_of_one_not_answered_for() { record_of_one_in_between(Other::NotAnswered); }
void record_of_one_gone_again() { record_of_one_in_between(Other::Gone); }

// And the power: picked while the other was on, so that one took it. The first one's own
// again, stored, flown and shown.
void power_of_one_unnamed_in_between() {
    Goggles g(true);
    auto next = std::make_shared<std::atomic<bool>>(false);
    kestrel_first(g);
    fake_bb.on_command = [next](const FakeBb::Command& c) { if (c.cmd == sky::CMD_SET_EV && !next->exchange(true)) other_on(Other::Unnamed); };
    // (Sent with the setting: applied before that one's ack is read.)
    g.model->camera().set(air::CameraField::EV, 1);
    g.model->air_radio().set_tx_power(100);
    check(within(4, [&] { return g.said("NOT STORED for sky_A1B2C3D4: a unit without a name is on the link"); }), "not stored");
    const uint64_t back = FakeBb::ms();
    check(within(15, [&] { return whole_handshake(3, back - 200); }), "the first one, back");
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    check(g.settings.get(radio::setting::air_tx_power_mw("sky_A1B2C3D4", 0)) == 500, "its own is what is stored");
    check(heard(3, back - 200).power == std::set<int>{500}, "what it is told");
    check(within(3, [&] { return g.model->air_radio().state().tx_power_want_mw == 500; }), "and what is shown");
}

// The radio does not answer who is on: not stored, and read again before anything is.
void the_radio_does_not_answer() {
    Goggles g(true);
    kestrel_first(g);
    auto done = std::make_shared<std::atomic<bool>>(false);
    fake_bb.on_command = [done](const FakeBb::Command& c) {
        if (c.cmd != sky::CMD_SET_SAT || done->exchange(true)) return;
        only_the_radio_thread_knows();
        fake_bb.no_status = 3;                             // (it is asked three times over)
    };
    g.model->camera().set(air::CameraField::SAT, 3);
    const auto stored = [&](const char* k) { return g.settings.get(radio::setting::air_camera("sky_A1B2C3D4", k)); };
    check(within(4, [&] { return g.said("CAMERA SETTINGS NOT STORED for sky_A1B2C3D4: the radio does not answer who is on the link"); }), "not stored");
    const uint64_t at = FakeBb::ms();
    check(stored("sat") == 9, "what was stays");
    check(within(12, [&] { return whole_handshake(1, at); }), "it is read again, as on a new link");
    check(heard(1, at).sat == std::set<int>{9}, "with its own settings");
    g.model->camera().set(air::CameraField::SAT, 5);
    check(within(8, [&] { return stored("sat") == 5; }), "and the next one is stored");
}
// ...with one unit paired it can only be that one.
void the_radio_does_not_answer_and_one_paired() {
    Goggles g(true, "A1:B2:C3:D4\n");
    kestrel_first(g);
    auto done = std::make_shared<std::atomic<bool>>(false);
    fake_bb.on_command = [done](const FakeBb::Command& c) {
        if (c.cmd != sky::CMD_SET_SAT || done->exchange(true)) return;
        only_the_radio_thread_knows();
        fake_bb.no_status = 3;
    };
    g.model->camera().set(air::CameraField::SAT, 3);
    check(within(4, [&] { return g.settings.get(radio::setting::air_camera("sky_A1B2C3D4", "sat")) == 3; }), "stored");
    check(!g.said("NOT STORED"), "nothing refused");
}

// A power picked as another unit has just linked and the state last polled is still "not
// linked": the radio itself knows better. Not the first one's power, stored or flown.
void power_in_the_poll_window() {
    Goggles g(true);
    auto radio = std::make_shared<std::thread::id>();
    kestrel_first(g);                                      // (its power: 500)
    fake_bb.on_command = [radio](const FakeBb::Command&) { *radio = std::this_thread::get_id(); };
    g.model->camera().set(air::CameraField::EV, 1);
    check(within(4, [&] { return !fake_bb.sent(sky::CMD_SET_EV).empty(); }), "(whose thread the radio's is)");
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    fake_bb.to_goggles(3, FakeBb::header(true, 41));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    fake_bb.link(0);
    check(within(4, [&] { return g.said("link state 2 -> 0"); }), "the first one goes");
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    {
        std::lock_guard<std::mutex> l(fake_bb.m);
        fake_bb.events_on = false;
        fake_bb.was_state = 0;
        fake_bb.told_now = *radio;
    }
    peer(0x11, 0x22, 0x33, 0x44);
    fake_bb.link(2);
    g.model->air_radio().set_tx_power(100);
    check(within(4, [&] { return g.said("POWER NOT STORED for sky_A1B2C3D4: sky_11223344 is on the link"); }), "it is not stored as the first one's");
    const auto stored = [&] { return g.settings.get(radio::setting::air_tx_power_mw("sky_A1B2C3D4", 0)); };
    check(stored() == 500, "whose own stays");
    check(within(3, [&] { const auto r = g.model->air_radio().state(); return r.want_back_n && r.tx_power_want_mw != 100; }), "and the menu is told");
    // The first one back, and nobody saw the other: on its own power again.
    fake_bb.link(0);
    peer(0xA1, 0xB2, 0xC3, 0xD4);
    const uint64_t back = FakeBb::ms();
    fake_bb.link(2);
    everyone_knows();
    check(within(15, [&] { return whole_handshake(3, back); }), "the first one, back");
    check(heard(3, back).power == std::set<int>{500}, "gets its own power");
    check(stored() == 500, "and it is still what is stored");
    // Picked with nobody on, by the radio's own word: the last one's, as ever.
    { std::lock_guard<std::mutex> l(fake_bb.m); fake_bb.events_on = true; }
    fake_bb.link(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    g.model->air_radio().set_tx_power(200);
    check(within(4, [&] { return stored() == 200; }), "a pick with no link is kept for it");
}

// A stock unit goes and a kestrel-air comes, with no event, and speaks before its name
// is looked at: the stock one's record stays.
void kestrel_after_stock_and_no_event() {
    Goggles g(false);
    fake_bb.kestrel = false;
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    fake_bb.link(2);
    check(within(8, [] { return whole_handshake(1); }), "the stock unit");
    check(within(15, [] { return fake_bb.sent(-1, FakeBb::ms() - 1200).empty(); }), "all of it said and done");
    fake_bb.events_on = false;
    fake_bb.link(0);
    fake_bb.kestrel = true;
    peer(0x11, 0x22, 0x33, 0x44);
    fake_bb.link(2);
    for (int i = 0; i < 5; i++) fake_bb.to_goggles(3, FakeBb::header(true, (uint16_t)(100 + i)));
    check(within(3, [&] { return g.said("WHAT IT RUNS NOT STORED for sky_A1B2C3D4: sky_11223344 is on the link"); }), "it is heard, and not kept");
    check(within(12, [&] { return g.runs("sky_11223344") == 0x100; }), "it gets its own record");
    check(g.runs("sky_A1B2C3D4") == 0, "and not the other's");
}

// A bandwidth change re-forms the link: the same unit keeps everything, video and
// all - and another one that is back in its place gets nothing of it.
void bandwidth_change(bool seen) {
    Goggles g(true);
    kestrel_first(g);
    const size_t had = fake_bb.sent(sky::CMD_SET_CONFIG).size();
    fake_bb.bandwidth(5, 3);
    fake_bb.link(0);
    if (seen) std::this_thread::sleep_for(std::chrono::milliseconds(700));
    fake_bb.link(2);
    check(within(3, [&] { return g.said("same link, video goes on"); }), "the same unit: the same link");
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    check(fake_bb.sent(sky::CMD_SET_CONFIG).size() == had, "with no handshake");
    check(g.link->air_is_kestrel(), "it is what it was");
    const uint64_t at = FakeBb::ms();
    fake_bb.bandwidth(3, 5);
    if (seen) {
        fake_bb.link(0);
        fake_bb.kestrel = false;
        peer(0x11, 0x22, 0x33, 0x44);
        std::this_thread::sleep_for(std::chrono::milliseconds(700));
        fake_bb.link(2);
    } else fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44});
    check(within(3, [&] { return g.said("NOT KNOWN TO BE WITH THE SAME UNIT"); }), "another one: seen to be");
    stock_now(g, 3, at);
    check(within(2, [&] { return g.model->radio().state().linked_peer == 0x11223344u; }), "and named");
}
void other_unit_in_a_bandwidth_change() { bandwidth_change(true); }
void other_unit_in_one_unseen() { bandwidth_change(false); }

// A library that tells of no link change, and a drone switched faster than its
// state is asked for.
void other_unit_and_no_event() {
    Goggles g(true);
    kestrel_first(g);
    fake_bb.events_on = false;
    const uint64_t at = FakeBb::ms();
    fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44});
    stock_now(g, 2, at);
    check(g.said("ANOTHER UNIT IS ON THE LINK, and no drop was said"), "seen by its name");
}
// ...in the middle of a handshake, with a keyframe wanted.
void other_unit_in_a_handshake_and_no_event() {
    Goggles g(true);
    own_settings(g, "sky_A1B2C3D4", 9, 500);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    auto n = std::make_shared<std::atomic<int>>(0);
    fake_bb.on_command = [n](const FakeBb::Command& c) {
        if (c.state != 2 || c.seq >= 0x40 || ++*n != 4) return;
        fake_bb.says = false;
        fake_bb.events_on = false;
        fake_bb.last_words_then(false, {0x11, 0x22, 0x33, 0x44});
        // Pictures of its own that ask for a keyframe, as another_unit_in_a_pause's.
        for (int i = 0; i < 8; i++) {
            std::vector<uint8_t> p = FakeBb::header(false, (uint16_t)(1 + i));
            const uint8_t slice[] = {0, 0, 0, 1, 0x02, 0x01, 0xD0, 0x11, 0x22, 0x33, 0x44, 0x55};
            p.insert(p.end(), slice, slice + sizeof slice);
            fake_bb.to_goggles(3, p);
        }
    };
    fake_bb.link(2);
    check(within(5, [&] { return n->load() >= 4; }), "the switch");
    const uint64_t at = FakeBb::ms();
    check(within(3, [&] { return g.said("the handshake is sky_A1B2C3D4's, and sky_11223344 is on the link"); }), "the next frame is not sent");
    check(within(12, [&] { return whole_handshake(2, at); }), "the stock unit's handshake");
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    check(early_asks(2) == 0, "nothing between its frames that stock would trip over");
    check(g.runs("sky_11223344") == 0, "not on record as a kestrel-air");
}

// The next unit is not named: it does not get a power that only the one before it
// can give.
void power_of_the_type_before() {
    Goggles g(true);
    g.settings.set(radio::setting::tx_power_mw, 500);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    fake_bb.link(2);
    check(within(8, [] { return whole_handshake(1); }), "the first unit");
    const std::string board = "board=472\n";               // a Lite+, up to 500 mW
    fake_bb.to_goggles(2, sky::Proto().build(0x50, (const uint8_t*)board.data(), board.size()));
    check(within(3, [&] { return g.model->air_radio().state().prj == AR_AIR_LITE_PLUS; }), "its type");
    fake_bb.link(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    check(g.model->air_radio().state().prj == 0, "gone with it, from the menu too");
    peer(0x66, 0, 0, 0);
    fake_bb.link(2);
    check(within(8, [] { return whole_handshake(2); }), "one without a name");
    check(heard(2).power == std::set<int>{100}, "on what any air unit can give");
}

// --ar8030-ap-index on this receiver: that one of the list and no other...
void one_of_the_list() {
    Goggles g(false, "A1:B2:C3:D4\n11:22:33:44\n", 1);
    peer(0x11, 0x22, 0x33, 0x44);
    link_at_second_frame();
    g.start();
    check(within(8, [&] { return g.said("--ar8030-ap-index 1: only 11:22:33:44 is linked with"); }), "said");
    check(within(12, [&] { return g.said("LINKED TO 11:22:33:44"); }), "it links");
    auto only = [](std::vector<uint8_t> who) { std::lock_guard<std::mutex> g(fake_bb.m); return fake_bb.ap == who && fake_bb.candidates == who; };
    check(only({0x11, 0x22, 0x33, 0x44}), "the radio is told of no other");
    // ...a bind of another included, which is kept for later.
    fake_bb.found = true;
    g.link->request_bind();
    check(within(20, [&] { return g.said("BOUND, BUT NOT LINKED WITH"); }), "a bind, and what it does not do");
    check(within(5, [&] { return g.said("bound peer saved"); }), "it is saved");
    check(within(2, [&] { return only({0x11, 0x22, 0x33, 0x44}); }), "the radio is still told of no other");
    std::ifstream f(g.dir + "/peer");
    std::stringstream s;
    s << f.rdbuf();
    for (const char* who : {"A1:B2:C3:D4", "11:22:33:44", "55:66:77:88"}) check(s.str().find(who) != std::string::npos, "the file has them all");
    // A unit that is on all the same is nobody that was asked for.
    fake_bb.link(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    peer(0xA1, 0xB2, 0xC3, 0xD4);
    fake_bb.link(2);
    check(within(8, [&] { return g.said("THE RADIO DOES NOT NAME"); }), "it is not taken for the one asked for");
    check(!g.said("LINKED TO A1:B2:C3:D4"), "nor linked with by its name");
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
void unit_switched_in_a_pause(bool events) {
    Goggles g(true);
    g.start();
    check(within(10, [] { return fake_bb.sent(-1).size() >= 10; }), "a start");
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    std::atomic<int> shown{0};
    fake_bb.on_video = [&shown, events] {
        if (++shown != 5) return;                 // four at the camera's pace make it live
        fake_bb.events_on = events;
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
void other_unit_in_a_pause() { unit_switched_in_a_pause(true); }
void other_unit_in_a_pause_and_no_event() { unit_switched_in_a_pause(false); }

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
    check(within(5, [] { return whole_handshake(1); }), "its own go");
    fake_bb.says = true;
    check(within(3, [&] { return g.runs("sky_11223344") == 0x100; }), "it is on its own record");
    check(g.runs("sky_A1B2C3D4") == 0, "and not on the other's");
    const std::string log = g.text();
    check(log.find("the air unit is kestrel-air") > log.find("is on the link - the rest"), "nor taken for anyone's before");
}

// What a unit says once, under the connect's handshake, is there when the link is
// taken up: its settings, its strips do not wait for it to say so again.
void said_during_the_connect() {
    Goggles g(false);
    auto n = std::make_shared<std::atomic<int>>(0);
    // The first look at the link's state after the handshake takes a while: the run
    // loop goes round before it, not knowing whether there is a link.
    fake_bb.on_status = [n] { if (*n >= 10) std::this_thread::sleep_for(std::chrono::milliseconds(1000)); };
    fake_bb.on_command = [n](const FakeBb::Command&) {
        if (++*n == 2) fake_bb.link(2);
        if (*n != 8) return;                                // once, and never again
        const std::string board = "board=472\n";
        fake_bb.to_goggles(2, sky::Proto().build(0x50, (const uint8_t*)board.data(), board.size()));
    };
    g.start();
    check(within(12, [&] { return g.said("handshake already went over it") || g.said("sending frames 0-"); }), "the connect's handshake does");
    check(within(5, [&] { return g.model->air_radio().state().prj == AR_AIR_LITE_PLUS; }), "and what it said meanwhile is taken");
}

// One unit asked for by its number, and there is none of that number.
void no_such_unit() {
    Goggles g(false, "", 3, false);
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
        {"last words under live video", last_words_under_live_video}, {"last words read slowly", last_words_read_slowly},
        {"last words without end", last_words_without_end},
        {"another unit before the first poll", other_unit_before_the_first_poll},
        {"another unit before the first read", other_unit_before_the_first_read},
        {"a setting after a switch and no event", setting_after_a_switch_and_no_event},
        {"a setting of another in between", setting_of_another_in_between},
        {"a setting of one unnamed in between", setting_of_one_unnamed_in_between},
        {"a setting of one gone again", setting_of_one_gone_again},
        {"what one unnamed in between runs", record_of_one_unnamed_in_between},
        {"what one gone again runs", record_of_one_gone_again},
        {"what one not answered for runs", record_of_one_not_answered_for},
        {"power of one unnamed in between", power_of_one_unnamed_in_between},
        {"the radio does not answer", the_radio_does_not_answer},
        {"the radio does not answer, one paired", the_radio_does_not_answer_and_one_paired},
        {"power in the poll window", power_in_the_poll_window},
        {"kestrel-air after stock and no event", kestrel_after_stock_and_no_event},
        {"another unit in a bandwidth change", other_unit_in_a_bandwidth_change}, {"another unit in one unseen", other_unit_in_one_unseen},
        {"another unit and no event", other_unit_and_no_event},
        {"another unit in a handshake and no event", other_unit_in_a_handshake_and_no_event},
        {"the power of the type before", power_of_the_type_before}, {"one of the list", one_of_the_list},
        {"another unit in a handshake", other_unit_in_a_handshake}, {"another unit in a pause", other_unit_in_a_pause},
        {"another unit in a pause and no event", other_unit_in_a_pause_and_no_event},
        {"heard before it is named", heard_before_it_is_named}, {"said during the connect", said_during_the_connect}, {"no such unit", no_such_unit},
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
