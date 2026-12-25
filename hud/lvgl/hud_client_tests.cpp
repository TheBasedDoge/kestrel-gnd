// A HUD renderer that fails must not take kestrel-gnd's UI loop or its log with
// it. One that stops answering and will not end when asked is killed and reaped
// from later updates, one renderer at a time. One that never gives a picture -
// the other style's, another build's - is said to be that once, and tried rarely.
// One that drew and then failed is back in half a second, however often.
#include "hud_protocol.hpp"
#include "hud_source.hpp"
#include "lvgl.h"
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

using namespace kestrel_ui;
static uint64_t now_us() {
    return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
static void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }
static std::string text(const std::string& file) { std::ifstream f(file); std::stringstream s; s << f.rdbuf(); return s.str(); }
static int count(const std::string& in, const char* what) {
    int n = 0;
    for (size_t i = 0; (i = in.find(what, i)) != std::string::npos; ++i) ++n;
    return n;
}

// This program as the renderer: what the file "mode" beside it says.
static int renderer(const std::string& dir) {
    { std::ofstream f(dir + "/starts", std::ios::app); f << "x\n"; }
    const std::string mode = text(dir + "/mode");
    if (mode == "refuse") return 1;                         // the other style's (hud_main.cpp)
    if (mode == "old") {                                    // another protocol's first word
        const uint8_t hello[16] = {0x4b, 0x48, 0x55, 0x44, 5, 0, 1, 0};
        if (write(3, hello, sizeof hello) < 0) return 1;
        usleep(200000);
        return 0;
    }
    hud_ipc::Layout layout; layout.width = 1920; layout.height = 1080;
    layout.regions.push_back({0, 0, 64, 64, hud_ipc::Role::Hud});
    hud_ipc::send(3, hud_ipc::Type::Hello, 0, hud_ipc::encode(layout));
    uint32_t slot = 0;
    for (;;) {
        hud_ipc::Packet p;
        if (!hud_ipc::receive(3, p)) { pollfd f{3, POLLIN, 0}; ::poll(&f, 1, 20); continue; }
        if (p.type != hud_ipc::Type::Data) continue;
        hud_ipc::Frame f; f.slot = slot; slot = 1 - slot; f.changed_regions = 1; f.damage[0] = {0, 0, 64, 64};
        hud_ipc::send(3, hud_ipc::Type::Frame, p.sequence, hud_ipc::encode(f));
        if (mode == "draw and die") { usleep(20000); return 1; }
    }
}

struct Run {
    std::string dir;
    int out = dup(1), err = dup(2);
    Run() {
        char d[] = "/tmp/hud-client-test.XXXXXX";
        check(mkdtemp(d), "mkdtemp");
        dir = d;
    }
    void mode(const char* m) { std::ofstream f(dir + "/mode"); f << m; }
    // Its log apart, while it is looked at.
    void log(const char* name) {
        fflush(stdout); fflush(stderr);
        const int f = open((dir + "/" + name).c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        dup2(f, 1); dup2(f, 2); close(f);
    }
    void unlog() { fflush(stdout); fflush(stderr); dup2(out, 1); dup2(err, 2); }
    int starts() const { return count(text(dir + "/starts"), "x"); }
    ~Run() {
        unlog(); close(out); close(err);
        for (const char* f : {"/mode", "/starts", "/log", "/log2", "/stuck-hud"}) unlink((dir + f).c_str());
        rmdir(dir.c_str());
    }
};
// `seconds` of the client's time, ten times as fast as they pass.
static void pass(HudClient& hud, uint64_t& t, double seconds) {
    HudData data;
    for (const uint64_t end = t + uint64_t(seconds * 1e6); t < end; t += 20000) { hud.update(data, t); usleep(2000); }
}

static void stuck() {
    Run r;
    const std::string script = r.dir + "/stuck-hud";
    { std::ofstream f(script); f << "#!/bin/sh\ntrap '' TERM\nwhile :; do sleep 1; done\n"; }
    chmod(script.c_str(), 0755);
    HudClient hud(1920, 1080, r.dir, script, HudStyle::Canopy);
    const pid_t first = hud.pid();
    HudData data;
    uint64_t slowest = 0;
    const uint64_t start = now_us();
    while (now_us() - start < 6000000) {
        const uint64_t t = now_us();
        hud.update(data, t);
        slowest = std::max(slowest, now_us() - t);
        usleep(20000);
    }
    std::printf("slowest update %llu us, restarts %llu, renderer %d -> %d\n", (unsigned long long)slowest,
                (unsigned long long)hud.restarts(), int(first), int(hud.pid()));
    check(slowest <= 50000, "an update waited for the stuck renderer");
    check(hud.restarts() >= 1, "the stalled renderer was not replaced");
    check(kill(first, 0) != 0, "the stalled renderer is still there");
}

static void never_a_picture(const std::string& self, const char* mode) {
    Run r;
    r.mode(mode);
    r.log("log");
    HudClient hud(1920, 1080, r.dir, self, HudStyle::Canopy);
    uint64_t t = now_us();
    pass(hud, t, 20);
    const bool dark = hud.dark();
    const int tries = r.starts();
    pass(hud, t, 70);
    const int later = r.starts();
    r.unlog();
    const std::string said = text(r.dir + "/log");
    std::printf("%s: %d starts in 20 s, %d in 90 s, %d lines\n", mode, tries, later, count(said, "\n"));
    check(dark, "a HUD that never draws is not known to be one");
    check(tries == 5, "five tries, further and further apart");
    check(later >= 6 && later <= 8, "then one every 30 s");
    check(count(said, "NO HUD:") == 1, "said once, loudly");
    check(count(said, "HUD_PROCESS") <= 5 && count(said, "HUD disconnected") <= 4, "and nothing logged after");
    // Put right while it runs: it is taken up, and that is said.
    r.mode("draw");
    r.log("log2");
    pass(hud, t, 35);
    r.unlog();
    check(!hud.dark() && hud.frames() > 0, "one that draws after all is used");
    check(count(text(r.dir + "/log2"), "there after all") == 1, "and said to be");
}

// One that cannot even be started, at the first: not the end of the goggles.
static void not_there(const std::string& self) {
    Run r;
    r.mode("draw");
    r.log("log");
    const std::string program = r.dir + "/stuck-hud";
    HudClient hud(1920, 1080, r.dir, program, HudStyle::Canopy);
    uint64_t t = now_us();
    pass(hud, t, 20);
    r.unlog();
    const std::string said = text(r.dir + "/log");
    std::printf("not there: %d lines\n", count(said, "\n"));
    check(hud.dark() && r.starts() == 0, "a HUD that is not there is known to be missing");
    check(count(said, "NO HUD:") == 1 && count(said, "Cannot start kestrel-hud") == 5, "said once, loudly");
    check(symlink(self.c_str(), program.c_str()) == 0, "symlink");
    pass(hud, t, 35);
    check(!hud.dark() && hud.frames() > 0, "and used once it is");
}

static void draws_and_dies(const std::string& self) {
    Run r;
    r.mode("draw and die");
    r.log("log");
    HudClient hud(1920, 1080, r.dir, self, HudStyle::Canopy);
    uint64_t t = now_us();
    pass(hud, t, 20);
    r.unlog();
    std::printf("drawing, then dying: %d starts in 20 s, %llu pictures\n", r.starts(), (unsigned long long)hud.frames());
    check(!hud.dark() && r.starts() >= 12, "one that draws comes back at once, every time");
}

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--ipc-fd") {
        std::string dir;
        for (int i = 1; i + 1 < argc; i += 2) if (std::string(argv[i]) == "--assets") dir = argv[i + 1];
        try { return renderer(dir); } catch (const std::exception&) { return 1; }
    }
    try {
        lv_init();                                          // its image cache
        char self[4096] = {};
        check(readlink("/proc/self/exe", self, sizeof self - 1) > 0, "/proc/self/exe");
        stuck();
        never_a_picture(self, "refuse");
        never_a_picture(self, "old");
        not_there(self);
        draws_and_dies(self);
        std::puts("OK");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
