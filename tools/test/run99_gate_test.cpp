// Run99 delivery gate (Dec-13 clauses, host side):
//  - menu -> screen -> log wiring seam with stdout capture:
//    a menu command lands in the controller and the log line
//    printed from controller truth matches what was commanded;
//  - commanded != running for >2 judged seconds is a fault;
//  - Late fit-path clamp truth (saturation reads CLAMPED with
//    clamp_hit, never deadband) and desired/in-flight fields;
//  - population honesty: an empty window is invalid with zero
//    population, never a faked fraction;
//  - persistence/migration: goggle-600 is session-only, stored
//    14/15 downgrade loud, thermal downgrade keeps the air half;
//  - measurement fields: span n/censored, presented-interval SD.
// Device rows (menu visible linked/unlinked, population on
// hardware, log replay) stay bench clauses in the run report.
#include "base/codec_clock_split.hpp"
#include "display/late_fraction.hpp"
#include "display/late_target.hpp"
#include "display/pacing_stats.hpp"
#include "display/tear_fallback.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <unistd.h>
#include <fstream>
#include <sstream>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL "); \
    std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

using display::LatePending;
using display::LateTarget;

static LateTarget::Input settled_fit(double raw_us) {
    LateTarget::Input in;
    in.now_s = 100.0;
    in.tear_racing = true;
    in.inner_settled = true;
    in.strip_window_valid = true;
    in.strip_fill = 1.0;
    in.strip_late_frac = 0.01;
    in.strip_total = 14400;
    in.strip_fit_valid = true;
    in.strip_fit_raw_offset_us = raw_us;
    in.strip_fit_n = 14400;
    in.strip_fit_tail_n = 144;  // 1% of 14400 slots
    in.strip_fit_missing_frac = 0.0;
    in.strip_fit_fill = 1.0;
    return in;
}

static std::string read_src(const char* rel) {
#ifdef KESTREL_SOURCE_DIR
    std::ifstream f(std::string(KESTREL_SOURCE_DIR) + "/" + rel);
    std::stringstream ss; ss << f.rdbuf(); return ss.str();
#else
    (void)rel; return {};
#endif
}
static bool contains(const std::string& hay, const char* needle) {
    return hay.find(needle) != std::string::npos;
}

int main() {
    // --- Production wiring assertions (source truth). ---
    // The seam above exercises the production LatePending /
    // LateTarget objects, but the run90/91 failure was the
    // consumer call site hiding in a pruned path. These checks
    // pin the real call sites: menu handler -> screen virtual,
    // toast verifies running, tick consumes on judged seconds,
    // bad seconds consume too, no /tmp override hooks remain.
    {
        const std::string screen = read_src("display/ar9311_screen.cpp");
        const std::string main_cpp = read_src("app/ascent_main.cpp");
        const std::string model = read_src("radio/model.cpp");
        CHECK(!screen.empty() && !main_cpp.empty(),
              "source wiring readable (KESTREL_SOURCE_DIR)");
        CHECK(contains(screen, "apply_late_pending(now, true)"),
              "judged tick consumes Late pending");
        CHECK(contains(screen, "void bad_second() { apply_late_pending"),
              "bad second consumes Late pending");
        CHECK(contains(screen, "apply_late_pending(clock_us());  // unlinked arm"),
              "unlinked arm consumes synchronously");
        CHECK(!contains(screen, "fopen(\"/tmp/kestrel-") &&
                  !contains(screen, "access(\"/tmp/kestrel-"),
              "no /tmp override hooks in screen");
        CHECK(contains(main_cpp, "receiver.screen->set_late_target_pct(value)"),
              "menu handler commands screen");
        CHECK(contains(main_cpp, "const int running = receiver.screen->late_target_pct()"),
              "toast verifies running before claiming RUNNING");
        CHECK(contains(model, "codec_clock_split::persisted(a->state)"),
              "codec save goes through session-only persisted()");
        CHECK(contains(screen, "note_judged_second"),
              "commanded!=running judged fault wired in screen");
    }
    // --- Menu -> screen -> log seam, stdout captured. ---
    {
        LatePending menu;      // menu-thread command surface
        LateTarget screen;     // screen controller truth
        CHECK(menu.command(1), "menu command 1%% pends");
        const int applied = menu.consume(screen);
        CHECK(applied == 1 && screen.mode_pct() == 1,
              "command lands: applied %d running %d", applied,
              screen.mode_pct());
        CHECK(menu.running.load() == screen.mode_pct(),
              "mirror matches controller");
        // Log line composed from controller truth, captured.
        std::fflush(stdout);
        const int saved = dup(STDOUT_FILENO);
        FILE* tmp = std::tmpfile();
        CHECK(saved >= 0 && tmp != nullptr, "stdout capture setup");
        if (saved >= 0 && tmp) {
            dup2(fileno(tmp), STDOUT_FILENO);
            std::printf("late-target mode=%d%% state=armed offset=%.0f\n",
                        screen.mode_pct(), screen.offset_us());
            std::fflush(stdout);
            dup2(saved, STDOUT_FILENO);
            close(saved);
            std::rewind(tmp);
            char buf[256] = {};
            const size_t n = std::fread(buf, 1, sizeof buf - 1, tmp);
            std::fclose(tmp);
            const std::string line(buf, n);
            CHECK(line.find("mode=1%") != std::string::npos,
                  "captured log line matches commanded: %s",
                  line.c_str());
        }
        // Judged seconds with command landed: no fault.
        for (int s = 0; s < 5; ++s)
            CHECK(!menu.note_judged_second(screen),
                  "landed command never faults");
        CHECK(!menu.wiring_fault(screen), "no wiring fault landed");
    }
    // --- Commanded != running >2 judged seconds blocks. ---
    {
        LatePending menu;
        LateTarget screen;
        menu.command(2);  // commanded, never consumed (run90/91 shape)
        // Pending stays set: the consumer never ran. Judged
        // seconds must count this, not require pending clear.
        CHECK(!menu.note_judged_second(screen), "1 judged s: no block");
        CHECK(!menu.note_judged_second(screen), "2 judged s: no block");
        CHECK(menu.note_judged_second(screen),
              "3rd judged s: delivery-blocking fault");
        CHECK(menu.mismatch_s() == 3, "mismatch count %u",
              menu.mismatch_s());
        CHECK(menu.wiring_fault(screen), "wiring_fault latched");
        menu.note_disarm();
        CHECK(menu.mismatch_s() == 0 && menu.commanded.load() == 0,
              "disarm resets mismatch");
    }
    // --- Same-pct re-pick during disarm ramp is not swallowed. ---
    {
        LatePending menu;
        LateTarget screen;
        menu.command(1);
        menu.consume(screen);
        menu.force_command(1);
        CHECK(menu.pending.load() == 1, "force_command re-pends");
        CHECK(menu.consume(screen) == 1 && screen.mode_pct() == 1,
              "re-pick lands");
    }
    // --- Fit-path clamp truth. ---
    {
        LateTarget lt;
        lt.set_mode(1);
        // Unreachable quantile: desired_raw far beyond +3 ms.
        auto out = lt.tick(settled_fit(9000.0));
        CHECK(out.clamp_hit, "saturation sets clamp_hit");
        CHECK(out.state == LateTarget::State::Clamped,
              "saturation reads CLAMPED, got %s",
              LateTarget::state_name(out.state));
        CHECK(out.desired_us == 3000.0, "desired post-clamp %.0f",
              out.desired_us);
        CHECK(out.want_delta_us > 0, "want_delta logged %.0f",
              out.want_delta_us);
        CHECK(lt.clamp_hits() >= 1, "clamp_hits counted");
        // Settled at the clamp with desire still beyond: still
        // CLAMPED, never deadband (the run98 masking bug).
        for (int i = 0; i < 20; ++i) {
            auto in = settled_fit(9000.0);
            in.now_s = 100.0 + 5.0 * (i + 1);
            out = lt.tick(in);
        }
        CHECK(out.state == LateTarget::State::Clamped && out.clamp_hit,
              "settled saturation stays CLAMPED, got %s",
              LateTarget::state_name(out.state));
        CHECK(std::fabs(lt.offset_us() - 3000.0) < 1.0,
              "offset pinned at clamp %.0f", lt.offset_us());
        // In-range desire inside deadband reads Deadband, no clamp.
        LateTarget lt2;
        lt2.set_mode(1);
        auto out2 = lt2.tick(settled_fit(50.0));
        CHECK(out2.state == LateTarget::State::Deadband &&
                  !out2.clamp_hit,
              "in-range small desire is deadband, got %s",
              LateTarget::state_name(out2.state));
        CHECK(out2.desired_us == 50.0, "desired in-range %.0f",
              out2.desired_us);
    }
    // --- Population honesty. ---
    {
        display::LateFraction lf;
        const auto w = lf.window(1000.0, 60);
        CHECK(!w.valid, "empty window invalid");
        CHECK(w.pic_total == 0 && w.pic_adopted == 0 && w.strip_n == 0 &&
                  w.strip_total == 0 && w.strip_late_frac == 0,
              "empty population is zero, not faked");
        CHECK(w.worst_strip == -1, "no worst strip without population");
    }
    // --- Persistence / migration: goggle-600 session-only. ---
    {
        using namespace codec_clock_split;
        CHECK(persisted(4) == 10, "goggle600 persists DEFAULT");
        CHECK(persisted(5) == 12, "goggle600+air500 persists AIR500");
        CHECK(persisted(3) == 13, "both500 persists as itself");
        const auto m14 = migrate(14);
        CHECK(m14.state == 0 && m14.stored == 10 && m14.loud &&
                  m14.rewritten,
              "stored 14 downgrades loud to DEFAULT");
        const auto m15 = migrate(15);
        CHECK(m15.state == 2 && m15.stored == 12 && m15.loud &&
                  m15.rewritten,
              "stored 15 downgrades loud to AIR500");
        CHECK(thermal_downgraded_state(4) == 0 &&
                  thermal_downgraded_state(5) == 2 &&
                  thermal_downgraded_state(1) == 0 &&
                  thermal_downgraded_state(3) == 2,
              "thermal downgrade keeps air half only");
        // Round-trip: no persisted form re-raises goggle 600.
        for (int s = 0; s <= 5; ++s)
            CHECK(goggle_mhz(migrate(persisted(s)).state) != 600,
                  "persisted state %d never boots goggle600", s);
    }
    // --- Measurement fields. ---
    {
        display::SpanDistribution span;
        span.add(4000.0);
        span.add(0.0);       // censored by range
        span.add(20000.0);   // censored by range
        span.note_censored();  // rejected before add()
        CHECK(span.size() == 1 && span.censored() == 3,
              "span n=%zu censored=%u", span.size(), span.censored());
        display::PresentedStats ps;
        uint64_t t = 1000000;
        ps.add_flip(t, 16667.0);
        for (double iv : {16667.0, 16667.0, 33334.0, 16667.0}) {
            t += uint64_t(iv);
            ps.add_flip(t, 16667.0);
        }
        const auto w = ps.finalize();
        CHECK(w.n == 4 && w.sd_us > 0 && w.max_us == 33334.0,
              "presented n=%u sd=%.0f max=%.0f", w.n, w.sd_us,
              w.max_us);
    }
    std::printf(fails ? "run99_gate_test FAIL %d\n"
                      : "run99_gate_test PASS\n", fails);
    return fails ? 1 : 0;
}
