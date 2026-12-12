// Slack Floor (display/slack_floor.hpp): the adaptive beam slack walk.
// The default floor (4.0 ms) must be today's two-level logic exactly;
// below it, steps are earned by net clean seconds and gated by the
// recent p01, the median holding the level, and zero torn/refused
// pressure. No display needed.
#include "display/commit_lead.hpp"
#include "display/slack_floor.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

using display::SlackFloor;
using Action = SlackFloor::Action;
using Block = SlackFloor::Block;

// A racing second at the given floor, phase holding `median`, recent
// p01 as given, no late flips or torn/refused pressure unless set.
SlackFloor::Tick clean_tick(double floor_us, double median_us, double p01_us) {
    SlackFloor::Tick t;
    t.median_us = median_us;
    t.p01_us = p01_us;
    t.floor_us = floor_us;
    return t;
}
// Feed n clean seconds holding the current level with a tight p01
// (predicted p01 clears the gate at every step).
SlackFloor::Event feed_clean(SlackFloor& sf, int n, double floor_us) {
    SlackFloor::Event e;
    for (int i = 0; i < n; ++i)
        e = sf.tick(clean_tick(floor_us, sf.level_us(), sf.level_us() - 800));
    return e;
}
}  // namespace

int main() {
    // The values themselves: 4.0 ms is the default (today's behaviour),
    // 3.0 / 2.5 / 2.0 the floors below it, nothing else valid.
    CHECK(display::kSlackFloorDefaultUs == 4000, "default floor is not 4000 us");
    CHECK(display::valid_slack_floor_us(4000) && display::valid_slack_floor_us(3000) &&
              display::valid_slack_floor_us(2500) && display::valid_slack_floor_us(2000),
          "an advertised floor is rejected");
    CHECK(!display::valid_slack_floor_us(0) && !display::valid_slack_floor_us(1500) &&
              !display::valid_slack_floor_us(3500) && !display::valid_slack_floor_us(6000),
          "an unadvertised floor is accepted");

    // Default floor = today, provably: run the machine against a
    // reimplementation of the old two-level logic (loose flag + net
    // clean count) over scripted seconds - late flips, torn/refused
    // pressure, wild medians and p01s, degraded /
    // racing-off seconds - and compare level and clean count after
    // every second. None of the new inputs may matter at floor 4.0.
    {
        SlackFloor sf;
        bool loose = false;
        unsigned old_clean = 0;
        // Deterministic pseudo-random seconds (LCG), biased clean so
        // the 60 net count is reached and the walk cycles.
        uint32_t rng = 0x12345678;
        auto rnd = [&] { rng = rng * 1664525 + 1013904223; return rng >> 16; };
        int loosened = 0, tightened = 0;
        for (int s = 0; s < 20000; ++s) {
            const unsigned late = (rnd() % 100 < 8) ? 1 + rnd() % 3 : 0;
            const bool suspended = rnd() % 1000 < 5;
            SlackFloor::Tick t;
            t.late_flips = late;
            t.torn = rnd() % 4;
            t.refused = rnd() % 3;
            t.median_us = double(rnd() % 16000);
            t.p01_us = double(rnd() % 8000);
            t.floor_us = 4000;
            SlackFloor::Event e;
            if (suspended) {
                sf.suspended(4000);
                old_clean = 0;  // degraded/off: count restarts, level survives
            } else {
                e = sf.tick(t);
                if (late > 0) {
                    if (!loose) { loose = true; old_clean = 0; }
                    else if (old_clean > 0) --old_clean;
                } else if (loose && ++old_clean >= 60) {
                    loose = false;
                    old_clean = 0;
                }
            }
            if (e.action == Action::Loosened) ++loosened;
            if (e.action == Action::SteppedDown) ++tightened;
            CHECK(sf.level_us() == (loose ? 6000 : 4000),
                  "default floor: level %.0f, old logic %s (second %d)",
                  sf.level_us(), loose ? "6000" : "4000", s);
            CHECK(sf.clean_s() == int(old_clean),
                  "default floor: clean %d, old logic %u (second %d)",
                  sf.clean_s(), old_clean, s);
            if (failures > 5) break;
        }
        CHECK(loosened > 10 && tightened > 10,
              "default-floor walk barely cycled (loosened %d, tightened %d)",
              loosened, tightened);
    }

    // The walk below 4 at floor 2.0: 20 net clean seconds for the
    // 1 ms step, 15 each below, stopping at the floor.
    {
        SlackFloor sf;
        SlackFloor::Event e = feed_clean(sf, 19, 2000);
        CHECK(sf.level_us() == 4000 && e.action == Action::None,
              "stepped to %.0f before 20 net clean seconds", sf.level_us());
        e = feed_clean(sf, 1, 2000);
        CHECK(e.action == Action::SteppedDown && e.from_us == 4000 && e.to_us == 3000 &&
                  e.clean_s == 20,
              "20th clean second did not step 4.0 -> 3.0");
        e = feed_clean(sf, 14, 2000);
        CHECK(sf.level_us() == 3000, "stepped below 3.0 before 15 net clean seconds");
        e = feed_clean(sf, 1, 2000);
        CHECK(e.action == Action::SteppedDown && e.to_us == 2500, "no step 3.0 -> 2.5");
        e = feed_clean(sf, 15, 2000);
        CHECK(e.action == Action::SteppedDown && e.to_us == 2000, "no step 2.5 -> 2.0");
        e = feed_clean(sf, 100, 2000);
        CHECK(sf.level_us() == 2000 && sf.clean_s() == 0,
              "walked below the 2.0 floor (level %.0f, clean %d)", sf.level_us(), sf.clean_s());
    }
    // A higher floor stops the walk there.
    {
        SlackFloor sf;
        feed_clean(sf, 20, 3000);
        CHECK(sf.level_us() == 3000, "floor 3.0: level %.0f after earning", sf.level_us());
        feed_clean(sf, 100, 3000);
        CHECK(sf.level_us() == 3000, "floor 3.0: walked to %.0f", sf.level_us());
    }

    // The p01 gate: at today's spread (p01 1.8 ms at the 4 ms level,
    // predicted 0.8 ms at 3 ms) the step is refused however clean the
    // link, logged once; when the spread shrinks (p01 2.1 ms,
    // predicted 1.1 ms) the next clean second steps - the clean count
    // was capped, not reset, while blocked.
    {
        SlackFloor sf;
        int blocked = 0;
        SlackFloor::Event e;
        for (int i = 0; i < 60; ++i) {
            e = sf.tick(clean_tick(2000, 4000, 1800));
            if (e.action == Action::Blocked) {
                ++blocked;
                CHECK(e.block == Block::P01 && e.predicted_p01_us == 800,
                      "blocked by the wrong gate or prediction");
            }
        }
        CHECK(sf.level_us() == 4000, "p01 gate let a wide-spread step through");
        CHECK(blocked == 1, "p01 block logged %d times, want once", blocked);
        CHECK(sf.clean_s() == 20, "clean count not capped while blocked (%d)", sf.clean_s());
        e = sf.tick(clean_tick(2000, 4000, 2100));
        CHECK(e.action == Action::SteppedDown && e.to_us == 3000,
              "shrunk spread did not step on the next clean second");
        // No p01 yet (buffer still filling) blocks like a failing p01.
        SlackFloor sf2;
        for (int i = 0; i < 25; ++i) e = sf2.tick(clean_tick(2000, 4000, -1));
        CHECK(sf2.level_us() == 4000, "stepped with no p01 samples");
    }

    // The median gate: a phase still converging (median 6 ms, p01
    // high) earns nothing below 4; once it holds the level, the step
    // goes. The prediction assumes a distribution centred on the
    // current target.
    {
        SlackFloor sf;
        SlackFloor::Event e;
        int blocked = 0;
        for (int i = 0; i < 40; ++i) {
            e = sf.tick(clean_tick(2000, 6000, 5000));
            if (e.action == Action::Blocked) {
                ++blocked;
                CHECK(e.block == Block::Median, "median gate reported as another block");
            }
        }
        CHECK(sf.level_us() == 4000 && blocked == 1,
              "unconverged phase stepped (level %.0f, blocks %d)", sf.level_us(), blocked);
        e = sf.tick(clean_tick(2000, 4100, 3300));
        CHECK(e.action == Action::SteppedDown, "settled median did not step");
    }

    // Torn/refused pressure: below 4 a torn or refused second is
    // dirty (net count -1) even with no late flip; the 6 -> 4 step
    // keeps today's definition and ignores them.
    {
        SlackFloor sf;
        feed_clean(sf, 10, 2000);
        SlackFloor::Tick t = clean_tick(2000, 4000, 3200);
        t.torn = 1;
        sf.tick(t);
        CHECK(sf.clean_s() == 9, "torn second counted clean below 4 (clean %d)", sf.clean_s());
        t = clean_tick(2000, 4000, 3200);
        t.refused = 1;
        sf.tick(t);
        CHECK(sf.clean_s() == 8, "refused second counted clean below 4 (clean %d)", sf.clean_s());
        // Loosen, then earn 6 -> 4 through torn/refused seconds.
        t = clean_tick(2000, 4000, 3200);
        t.late_flips = 1;
        SlackFloor::Event e = sf.tick(t);
        CHECK(e.action == Action::Loosened && sf.level_us() == 6000, "no loosen on late flip");
        for (int i = 0; i < 60; ++i) {
            t = clean_tick(2000, 6000, 5200);
            t.torn = 2;
            t.refused = 1;
            e = sf.tick(t);
        }
        CHECK(e.action == Action::SteppedDown && e.to_us == 4000 && e.clean_s == 60,
              "6 -> 4 did not keep today's clean definition");
    }

    // A late flip from the bottom loosens straight to 6, and the walk
    // back down re-earns every step.
    {
        SlackFloor sf;
        feed_clean(sf, 20 + 15 + 15, 2000);
        CHECK(sf.level_us() == 2000, "setup: not at 2.0");
        SlackFloor::Tick t = clean_tick(2000, 2000, 1200);
        t.late_flips = 2;
        SlackFloor::Event e = sf.tick(t);
        CHECK(e.action == Action::Loosened && e.from_us == 2000 && e.to_us == 6000,
              "late flip at 2.0 did not loosen straight to 6");
        feed_clean(sf, 59, 2000);
        CHECK(sf.level_us() == 6000, "tightened before 60 net clean seconds");
        feed_clean(sf, 1, 2000);
        CHECK(sf.level_us() == 4000, "no 6 -> 4 after 60 net clean seconds");
        feed_clean(sf, 20, 2000);
        CHECK(sf.level_us() == 3000, "walk back down did not re-earn 4 -> 3");
    }

    // Floor raised live above the level: the level lifts at once and
    // the count restarts. Floor lowered live: nothing drops - it only
    // permits future steps, earned from zero.
    {
        SlackFloor sf;
        feed_clean(sf, 20 + 15 + 15, 2000);
        sf.tick(clean_tick(3000, 2000, 1200));  // floor 2.0 -> 3.0 live
        CHECK(sf.level_us() == 3000 && sf.clean_s() == 0,
              "raised floor did not lift the level (%.0f, clean %d)",
              sf.level_us(), sf.clean_s());
        sf.tick(clean_tick(2000, 3000, 2200));  // lowered again
        CHECK(sf.level_us() == 3000 && sf.clean_s() == 1,
              "lowered floor dropped the target at once (%.0f)", sf.level_us());
        // Raising while suspended (degraded) lifts it too, so the
        // target that resumes is never below the floor.
        feed_clean(sf, 14, 2000);
        CHECK(sf.level_us() == 2500, "setup: not at 2.5");
        sf.suspended(4000);
        CHECK(sf.level_us() == 4000, "suspended floor raise did not lift (%.0f)", sf.level_us());
    }

    // Raise-then-lower inside one tick interval: the menu thread
    // raised the live target and remembers it (raise_to at the next
    // tick); the level must move to the raised target even though
    // the floor is back down, or the walk - already at its floor -
    // would never re-descend.
    {
        SlackFloor sf;
        feed_clean(sf, 20 + 15 + 15, 2000);
        CHECK(sf.level_us() == 2000, "setup: not at 2.0");
        sf.raise_to(4000);  // floor raised to 4.0, then lowered again
        sf.tick(clean_tick(2000, 4000, 3200));
        CHECK(sf.level_us() == 4000 && sf.clean_s() == 1,
              "raise-then-lower lost the raised level (%.0f, clean %d)",
              sf.level_us(), sf.clean_s());
        feed_clean(sf, 19, 2000);
        CHECK(sf.level_us() == 3000, "walk did not re-descend after raise-then-lower");
        // raise_to never lowers: a late flip may have loosened past it.
        SlackFloor::Tick t = clean_tick(2000, 3000, 2200);
        t.late_flips = 1;
        sf.tick(t);
        CHECK(sf.level_us() == 6000, "setup: not loosened");
        sf.raise_to(4000);
        CHECK(sf.level_us() == 6000, "stale raise lowered the loosened level");
        sf.raise_to(3500);  // not a level: ignored
        CHECK(sf.level_us() == 6000, "unadvertised raise moved the level");
    }

    // Degraded: the level survives, the clean count restarts, and
    // re-earning takes the full count again.
    {
        SlackFloor sf;
        feed_clean(sf, 20, 2000);
        feed_clean(sf, 10, 2000);  // 10 of 15 toward 2.5
        for (int i = 0; i < 30; ++i) sf.suspended(2000);
        CHECK(sf.level_us() == 3000 && sf.clean_s() == 0,
              "degraded lost the level or kept the count (%.0f, %d)",
              sf.level_us(), sf.clean_s());
        feed_clean(sf, 14, 2000);
        CHECK(sf.level_us() == 3000, "stepped on pre-degrade credit");
        feed_clean(sf, 1, 2000);
        CHECK(sf.level_us() == 2500, "no step after re-earning post-degrade");
    }

    // A fresh screen starts the walk at the base; a loosened level is
    // left as today.
    {
        SlackFloor sf;
        feed_clean(sf, 20 + 15, 2000);
        sf.fresh_start();
        CHECK(sf.level_us() == 4000 && sf.clean_s() == 0, "fresh start kept a below-4 level");
        SlackFloor::Tick t = clean_tick(2000, 4000, 3200);
        t.late_flips = 1;
        sf.tick(t);
        sf.fresh_start();
        CHECK(sf.level_us() == 6000, "fresh start cleared the loosened level");
    }

    // The percentile helper matches the log line's index definition.
    {
        std::vector<double> v;
        for (int i = 0; i < 300; ++i) v.push_back(double(i * 10));
        CHECK(display::slack_percentile_us(v, 0.01) == 20, "p01 index differs from the log's");
        CHECK(display::slack_percentile_us(v, 0.5) == 1490, "p50 index differs from the log's");
        CHECK(display::slack_percentile_us({}, 0.01) == -1, "empty percentile is not -1");
        CHECK(v.front() == 0 && v.back() == 2990, "percentile disturbed the caller's samples");
    }

    // Simulated distributions: slack centred on the 4 ms level, tight
    // (sigma 0.7 ms, the shrunk spread) vs wide (sigma 1.5 ms, about
    // today's). The tight one's p01 clears the gate for 4 -> 3; the
    // wide one's does not. Deterministic Box-Muller over an LCG.
    {
        auto simulate = [](double sigma_us) {
            uint32_t rng = 0x9e3779b9;
            auto uniform = [&] {
                rng = rng * 1664525 + 1013904223;
                return (rng >> 8) / double(1 << 24);
            };
            std::vector<double> samples;
            for (int i = 0; i < 600; ++i) {
                const double u1 = std::max(uniform(), 1e-9), u2 = uniform();
                const double z = std::sqrt(-2 * std::log(u1)) * std::cos(2 * M_PI * u2);
                samples.push_back(4000 + z * sigma_us);
            }
            return display::slack_percentile_us(samples, 0.01);
        };
        const double tight = simulate(700), wide = simulate(1500);
        std::printf("simulated p01 at 4 ms level: sigma 0.7 ms -> %.0f us, sigma 1.5 ms -> %.0f us\n",
                    tight, wide);
        CHECK(tight - 1000 >= display::kSlackP01ClearUs,
              "tight distribution's predicted p01 %.0f fails the gate", tight - 1000);
        CHECK(wide - 1000 < display::kSlackP01ClearUs,
              "wide distribution's predicted p01 %.0f passes the gate", wide - 1000);
        // And through the machine: the wide distribution never steps,
        // the tight one steps on the 20th clean second.
        SlackFloor sf_wide, sf_tight;
        for (int i = 0; i < 60; ++i) sf_wide.tick(clean_tick(2000, 4000, wide));
        for (int i = 0; i < 20; ++i) sf_tight.tick(clean_tick(2000, 4000, tight));
        CHECK(sf_wide.level_us() == 4000, "wide simulated link stepped below 4");
        CHECK(sf_tight.level_us() == 3000, "tight simulated link did not step to 3");
    }

    // Commit Lead invariance: slack is deadline space. The same
    // arrival pattern against the 1.2 ms lead (phase re-centred 0.8 ms
    // later, ready times 0.8 ms later) gives identical slacks, so the
    // floor logic needs no lead special case.
    {
        const uint64_t vblank = 1000000, frame = 16667;
        std::vector<double> at_20, at_12;
        for (int i = 0; i < 60; ++i) {
            const uint64_t ready = vblank + frame - 2000 - 4000 + uint64_t((i * 137) % 3000);
            at_20.push_back(display::commit_slack_us(ready, vblank, frame, 2000));
            at_12.push_back(display::commit_slack_us(ready + 800, vblank, frame, 1200));
        }
        CHECK(at_20 == at_12, "slack distribution moved with the commit lead");
        CHECK(display::slack_percentile_us(at_20, 0.01) ==
                  display::slack_percentile_us(at_12, 0.01),
              "p01 moved with the commit lead");
    }

    if (failures) {
        std::printf("slack_floor_test: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("slack_floor_test: ok\n");
    return 0;
}
