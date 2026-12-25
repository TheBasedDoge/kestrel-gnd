// A HUD renderer that stops answering, and will not end when asked, must not
// hold kestrel-gnd's UI loop: it is killed and reaped from later updates, and
// one renderer runs at a time.
#include "hud_source.hpp"
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

static uint64_t now_us() {
    return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

int main() {
    try {
        char dir[] = "/tmp/hud-client-test.XXXXXX";
        if (!mkdtemp(dir)) throw std::runtime_error("mkdtemp");
        const std::string script = std::string(dir) + "/stuck-hud";
        { std::ofstream f(script); f << "#!/bin/sh\ntrap '' TERM\nwhile :; do sleep 1; done\n"; }
        chmod(script.c_str(), 0755);
        kestrel_ui::HudClient hud(1920, 1080, dir, script, kestrel_ui::HudStyle::Canopy);
        const pid_t first = hud.pid();
        kestrel_ui::HudData data;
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
        if (slowest > 50000) throw std::runtime_error("an update waited for the stuck renderer");
        if (hud.restarts() < 1) throw std::runtime_error("the stalled renderer was not replaced");
        if (kill(first, 0) == 0) throw std::runtime_error("the stalled renderer is still there");
        unlink(script.c_str()); rmdir(dir);
        std::puts("OK");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
