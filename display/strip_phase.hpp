#pragma once
// Per-strip phase measurement (run 86, log-only): for every strip,
// when it finished decoding relative to the panel beam reaching
// that strip's first row.
//
//   phase_i = beam_reach(vblank, row_i) - done_i        [us]
//
// vblank is the same predicted vblank the picture margin uses
// (vblank_for(strip-0 decode end), ar9311_screen.cpp), row_i is
// the strip's first source row scaled to panel rows by
// beam_reach_us, done_i is SliceTimes::s[i].done_us (its rows
// decoded, CLOCK_MONOTONIC us). Sign matches pic margin:
// positive = strip finished AHEAD of the beam reaching its first
// row (rows not yet scanned, new picture shows whole there);
// negative = beam had already passed its first row when decode
// finished (that band tears / shows next refresh). For the last
// strip, phase_last is exactly pic margin when whole-picture
// dec_end equals the last strip's done stamp. Strip 0's phase is
// vblank - done_0 (row 0): slack plus roughly the commit lead,
// without slack's deadline wrap.
//
// Nothing reads this for control. Accumulation is per 5 s log
// window beside pic_margin_us_; missing/late strips are counted,
// never zero-filled.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "display/commit_timing.hpp"

namespace display {

inline bool strip_phase_us(double vblank_us, uint32_t row,
                           uint32_t source_height, uint32_t panel_height,
                           double row_time_us, uint64_t done_us,
                           double& phase_us) {
    if (!(vblank_us > 0) || !done_us || row >= source_height) return false;
    const double reach =
        beam_reach_us_d(vblank_us, row, source_height, panel_height, row_time_us);
    if (!reach) return false;
    phase_us = reach - double(done_us);
    // A phase beyond ~1.2 refreshes cannot belong to this vblank
    // (stale slice stamps, picture from another epoch): refuse it
    // rather than log a wrap artefact as a measurement.
    if (std::fabs(phase_us) > 20000.0) return false;
    return true;
}

struct StripPhaseStats {
    static constexpr int kStrips = 4;
    std::vector<double> phase[kStrips];  // us, this window
    unsigned missing[kStrips] = {};      // expected strip, no done stamp
    unsigned invalid = 0;                // stamps refused (see above)
    unsigned pictures = 0;               // pictures offered
    unsigned boundary_pics = 0;          // anchor rolled (phase0 > refresh), unwrapped

    void reserve(size_t n) {
        for (auto& v : phase) v.reserve(n);
    }
    void clear() {
        for (auto& v : phase) v.clear();
        for (auto& m : missing) m = 0;
        invalid = 0;
        pictures = 0;
        boundary_pics = 0;
    }
    // Per-picture result for the late-fraction shadow (run 87):
    // worst (minimum) strip phase, unwrapped, and whether the
    // anchor had rolled. judged=false: no strip had a usable
    // stamp - the picture is missing, never zero-filled.
    struct Picture {
        bool judged = false;
        double worst_us = 0;
        int worst_strip = -1;
        bool boundary = false;
        double phase_us[kStrips] = {};
        bool have[kStrips] = {};
        int expected = 0;
    };
    // One picture: rows/done per strip (done 0 = missing), expected
    // = strips the picture had (2..4 judged; anything else counted
    // invalid and skipped whole).
    Picture add_picture(double vblank_us, const uint32_t* rows,
                        const uint64_t* done_us, int expected,
                        uint32_t source_height, uint32_t panel_height,
                        double row_time_us, double refresh_us = 16667.0,
                        bool front_mode = true) {
        Picture pic; pic.expected = expected;
        ++pictures;
        if (expected < 1 || expected > kStrips) { ++invalid; return pic; }
        double ph[kStrips];
        bool have[kStrips] = {};
        for (int i = 0; i < expected; ++i) {
            if (!done_us[i]) { ++missing[i]; continue; }
            if (strip_phase_us(vblank_us, rows[i], source_height,
                               panel_height, row_time_us, done_us[i], ph[i]))
                have[i] = true;
            else
                ++invalid;
        }
        // Anchor roll (phase-boundary audit S1): strip 0 crossing
        // vblank-0.8ms rolls the anchor vblank +1 refresh, so
        // every phase jumps +refresh. Cliff window is phase0 >
        // refresh (phase0 9-11 ms is normal at Phase +3..+8).
        // Front mode: unwrap by -refresh so percentiles judge one
        // population; counted in boundary_pics. Gated mode anchor
        // comes from the gate, not rolled the same way: no unwrap.
        double unwrap = 0;
        if (front_mode && have[0] && ph[0] > refresh_us) {
            unwrap = refresh_us;
            ++boundary_pics;
        }
        pic.boundary = unwrap != 0;
        for (int i = 0; i < expected; ++i)
            if (have[i]) {
                const double v = ph[i] - unwrap;
                phase[i].push_back(v);
                pic.phase_us[i] = v; pic.have[i] = true;
                if (!pic.judged || v < pic.worst_us) {
                    pic.worst_us = v;
                    pic.worst_strip = i;
                }
                pic.judged = true;
            }
        return pic;
    }
    struct Summary {
        unsigned n = 0;
        double p05 = 0, p50 = 0, p95 = 0, min = 0;
        bool valid = false;
    };
    Summary summary(int strip) const {
        Summary s;
        if (strip < 0 || strip >= kStrips || phase[strip].empty()) return s;
        std::vector<double> v = phase[strip];
        std::sort(v.begin(), v.end());
        const auto at = [&](double q) {
            return v[size_t(q * double(v.size() - 1))];
        };
        s.n = unsigned(v.size());
        s.min = v.front();
        s.p05 = at(0.05);
        s.p50 = at(0.50);
        s.p95 = at(0.95);
        s.valid = true;
        return s;
    }
    // Worst strip by p05 (the tail that tears), -1 with no samples.
    // Ties go to the lower strip index.
    int worst_strip(double* worst_p05 = nullptr) const {
        int worst = -1;
        double wp = 0;
        for (int i = 0; i < kStrips; ++i) {
            const Summary s = summary(i);
            if (!s.valid) continue;
            if (worst < 0 || s.p05 < wp) { worst = i; wp = s.p05; }
        }
        if (worst_p05) *worst_p05 = wp;
        return worst;
    }
};

}  // namespace display
