// RADIO > Radio Frame, through the goggles' whole radio link (kg_radio) on a
// stand-in radio: the short frame is asked of the radio, of kestrel-air only,
// and the log says which one then runs.
#include "fake_bb.hpp"
#include "radio/ar8030_link.hpp"
#include "radio/ar8030_policy.hpp"
#include "radio/frame_proof.hpp"
#include "radio/model.hpp"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

namespace {
void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }
constexpr uint32_t kSetFrame = BB_REQUEST(BB_REQ_SET, 16);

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

void proof() {
    using P = radio::FrameProof;
    check(radio::tdd_frame_mode(3250.56) == 2 && radio::tdd_frame_mode(4650.88) == 2, "the short frames");
    check(radio::tdd_frame_mode(4233.60) == 0 && radio::tdd_frame_mode(5633.92) == 0, "the standard ones");
    check(radio::tdd_frame_mode(0) == -1 && radio::tdd_frame_mode(5000) == -1, "neither");
    P p;
    check(p.see(-1, 0, 4233.60, 5000) == P::Say::Nothing, "nothing asked, nothing to say");
    check(p.see(2, 10000, 4233.60, 10500) == P::Say::Nothing, "the change takes some frames");
    check(p.see(2, 10000, 3250.56, 11000) == P::Say::AsAsked, "as asked, said");
    check(p.see(2, 10000, 3250.56, 11100) == P::Say::Nothing, "once");
    check(p.see(2, 10000, 4233.60, 20000) == P::Say::Nothing, "one odd read is no mismatch");
    check(p.see(2, 10000, 4233.60, 20100) == P::Say::Nothing, "nor two");
    check(p.see(2, 10000, 4233.60, 20200) == P::Say::Mismatch, "three are");
    check(p.see(2, 10000, 4233.60, 40000) == P::Say::Nothing, "not at every read");
    check(p.see(2, 10000, 4233.60, 50200) == P::Say::Mismatch, "but again while it lasts");
    check(p.see(2, 60000, 0, 65000) == P::Say::Nothing && p.see(2, 60000, 0, 70000) == P::Say::Unknown &&
          p.see(2, 60000, 0, 99000) == P::Say::Nothing, "not measurable: said once");
}
}  // namespace

int main() {
    proof();

    char dir[] = "/tmp/kestrel-frame-XXXXXX";
    check(mkdtemp(dir), "a directory");
    const std::string d = dir, log = d + "/log";
    { std::ofstream f(d + "/peer"); f << "A1:B2:C3:D4\n"; }
    const int out = dup(1);
    check(freopen(log.c_str(), "w", stdout), "the log");
    setvbuf(stdout, nullptr, _IOLBF, 0);
    auto said = [&](const char* what) { std::ifstream f(log); std::stringstream s; s << f.rdbuf(); return s.str().find(what) != std::string::npos; };

    Settings settings;
    settings.load(d + "/settings");
    radio::Model model(settings);
    Ar8030Config c;                       // as app/ascent_main.cpp has it
    c.uplink = gnd::uplink_load();
    c.native_sdio = true;
    c.pairing_file = d + "/peer";
    c.radio_fw = 1;
    c.replay_stock_rf = 0;                // stock's setup is not replayed: the ask must not hang on it
    ar8030_load_policy(c, settings, 40);
    std::atomic<bool> stop{false};
    const VideoCodec codec = VideoCodec::H265;
    Ar8030Link link(model, c, settings, codec, std::make_shared<NoVideo>(), &stop);
    std::thread run([&] { link.run(); });
    int rc = 0;
    try {
        check(within(10, [] { return !fake_bb.sent(-1).empty(); }), "the link starts");

        // A kestrel-air, and nothing picked: the standard frame, stock's.
        fake_bb.link(2);
        check(within(12, [&] { return said("radio frame measured: 5633.92 us, STANDARD as asked"); }), "STANDARD is the default");
        check(fake_bb.asked(kSetFrame, 2) == 0, "SHORT is not asked for");

        // SHORT, picked: asked, kept, asked again at the next link-up, and what
        // the radio then runs is said.
        model.radio().set_frame(2);
        check(within(5, [] { return fake_bb.asked(kSetFrame, 2) > 0; }), "SHORT from the menu");
        check(within(3, [&] { return settings.get(radio::setting::ar8030_frame_mode) == 2; }), "and kept");
        check(within(5, [&] { return said("radio frame measured: 4650.88 us, SHORT as asked"); }), "and measured");
        fake_bb.link(0);
        std::this_thread::sleep_for(std::chrono::milliseconds(700));
        const uint64_t again = FakeBb::ms();
        fake_bb.link(2);
        check(within(12, [&] { return fake_bb.asked(kSetFrame, 2, again) > 0; }), "SET 16 = 2 at a link-up, with replay_stock_rf 0");

        // From the menu, STANDARD and back.
        model.radio().set_frame(0);
        check(within(5, [&] { return fake_bb.asked(kSetFrame, 0, again) > 0; }), "STANDARD from the menu");
        // The radio says yes and stays where it is.
        fake_bb.frame_moves = false;
        model.radio().set_frame(2);
        check(within(5, [&] { return said("RADIO FRAME MISMATCH: SHORT asked, 5633.92 us measured, which is STANDARD"); }), "taken and not run: loud");
        fake_bb.frame_moves = true;
        fake_bb.frame_rc = -7;
        model.radio().set_frame(0);
        check(within(5, [&] { return said("radio frame STANDARD asked: REFUSED"); }), "refused: loud");
        fake_bb.frame_rc = 0;
        model.radio().set_frame(2);

        // Down and up again before the loop looks, and it is a stock unit now,
        // which has not said so yet: the kestrel-air's class does not hold for it.
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        fake_bb.says = false;
        const uint64_t swap = FakeBb::ms();
        fake_bb.last_words_then(false, {0xA1, 0xB2, 0xC3, 0xD4});   // the kestrel-air's still queued as the link goes
        std::this_thread::sleep_for(std::chrono::milliseconds(6000));
        check(fake_bb.asked(kSetFrame, 2, swap) == 0, "a unit that has not said what it is gets no frame asked");
        fake_bb.says = true;
        check(within(5, [&] { return said("stock air app: the radio frame stays standard"); }), "a stock unit keeps the standard frame");
        check(fake_bb.asked(kSetFrame, 2, swap) == 0, "and none is asked on its link");
    } catch (const std::exception& e) {
        dprintf(out, "radio_frame_test: %s\n", e.what());
        std::ifstream f(log);
        std::stringstream s;
        s << f.rdbuf();
        const std::string t = s.str();
        dprintf(out, "%s\n", t.size() > 6000 ? t.c_str() + t.size() - 6000 : t.c_str());
        rc = 1;
    }
    stop = true;
    run.join();
    if (!rc) dprintf(out, "radio_frame_test: ok\n");
    return rc;
}
