#pragma once
// Per-strip phase measurement (run 86, log-only): for every strip,
// when it finished decoding relative to the panel beam reaching
// that strip's first row.
//
//   phase_i = beam_reach(vblank, row_i) - done_i        [us]
//
// vblank is the refresh RefreshAssigner (below) assigns from
// the predicted vblank the picture margin uses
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

// Refresh assignment (run 112): which vblank a picture's phases
// judge against. The caller offers v_next, the next predicted
// vblank for strip 0's done stamp (commit_vblank_for_us grid,
// cliff included), and the expected phase0 under current
// settings (lock target plus Early offset; Phase +8 expects
// ~14 ms). raw = v_next - strip0_done is the phase0 if v_next
// is the picture's refresh. Two ways raw lies:
//
//   Cliff roll: strip 0 done inside the 0.8 ms commit cliff
//   rolls v_next one refresh late, raw > period. Assigned is
//   v_next - period, boundary=true. Unconditional: genuine
//   phase0 never exceeds a period (Early caps at 16.6 ms).
//
//   Post-vblank slip alias: strip 0 done just AFTER its vblank
//   (true phase0 ~ -1 ms) makes v_next the following refresh,
//   raw ~ period - 1 ms, reading as a very early strip. A raw
//   more than half a period above expectation is a candidate:
//   either slip alias (true phase0 = raw - period) or genuine
//   Early. Cadence continuity decides: predicted phase0 from
//   the previous assigned picture, carried by strip 0's done
//   cadence (slip = done - (prev_done + k*period), k = whole
//   periods between dones; predicted = prev_phase0 - slip).
//   raw - predicted > period/2: the done cadence belongs to
//   the earlier refresh, unwrap to v_next - period,
//   alias_unwrapped=true. Otherwise cadence-consistent:
//   genuine Early, keep v_next. Non-candidates keep v_next
//   (Phase +8 at expected 14 ms: threshold 22.3 ms, never a
//   candidate).
//
//   Cold start: a candidate with no previous state is
//   ambiguous=true; the caller censors it (counts missing,
//   never judges it early). It seeds tentative state at the
//   genuine-Early reading so the next cadence-consistent
//   candidate judges instead of censoring forever (Early-high
//   steady from cold). Residual, pinned by test: a slip-steady
//   stream from cold is censored once, then reads genuine
//   Early from the second picture - cadence alone cannot tell
//   steady slip from steady Early without a prior picture or
//   a trusted expected margin. State updates only on
//   non-ambiguous pictures (plus the tentative seed); call
//   reset() on relink / mode / Early change so continuity is
//   never carried across a re-acquisition.
struct RefreshAssigner {
    struct Assignment {
        double vblank_us = 0;      // assigned refresh (censor if ambiguous)
        bool boundary = false;     // cliff roll: assigned v_next - period
        bool alias_unwrapped = false;  // slip alias: assigned v_next - period
        bool ambiguous = false;    // no prior state: caller censors
    };
    void reset() {
        have_prev_ = false;
        tentative_ = false;
        prev_phase0_us_ = 0;
        prev_done_us_ = 0;
    }
    bool tentative() const { return tentative_; }
    Assignment assign(double v_next_us, uint64_t strip0_done_us,
                      double period_us, double expected_margin_us) {
        Assignment a;
        a.vblank_us = v_next_us;
        if (!std::isfinite(v_next_us) || !(v_next_us > 0) ||
            !strip0_done_us || !std::isfinite(period_us) ||
            !(period_us > 0) || !std::isfinite(expected_margin_us)) {
            a.ambiguous = true;  // unjudgeable input, state untouched
            return a;
        }
        const double raw = v_next_us - double(strip0_done_us);
        if (raw > period_us) {  // cliff roll
            a.vblank_us = v_next_us - period_us;
            a.boundary = true;
            seed(raw - period_us, strip0_done_us);
            return a;
        }
        if (raw <= expected_margin_us + period_us / 2) {
            seed(raw, strip0_done_us);  // non-candidate, as given
            return a;
        }
        const double gap = double(strip0_done_us) - double(prev_done_us_);
        if (have_prev_ && (gap <= 0 || gap > 2.5 * period_us))
            have_prev_ = false;  // cadence break: continuity expired
        if (!have_prev_) {  // cold candidate: censor, seed tentative
            a.ambiguous = true;
            seed(raw, strip0_done_us);
            tentative_ = true;
            return a;
        }
        const double delta = double(strip0_done_us) - double(prev_done_us_);
        const double slip =
            delta - std::round(delta / period_us) * period_us;
        const double predicted = prev_phase0_us_ - slip;
        if (raw - predicted > period_us / 2) {  // slip alias
            a.vblank_us = v_next_us - period_us;
            a.alias_unwrapped = true;
            seed(raw - period_us, strip0_done_us);
        } else {  // cadence-consistent genuine Early
            seed(raw, strip0_done_us);
        }
        return a;
    }

  private:
    void seed(double assigned_phase0_us, uint64_t done_us) {
        have_prev_ = true;
        tentative_ = false;
        prev_phase0_us_ = assigned_phase0_us;
        prev_done_us_ = done_us;
    }
    bool have_prev_ = false;
    bool tentative_ = false;
    double prev_phase0_us_ = 0;
    uint64_t prev_done_us_ = 0;
};

struct StripPhaseStats {
    static constexpr int kStrips = 4;
    std::vector<double> phase[kStrips];  // us, this window
    unsigned missing[kStrips] = {};      // expected strip, no done stamp
    unsigned invalid = 0;                // stamps refused (see above)
    unsigned pictures = 0;               // pictures offered
    unsigned boundary_pics = 0;          // cliff-rolled anchor (assigner boundary)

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
    // worst (minimum) strip phase against the assigned vblank,
    // and whether the anchor had cliff-rolled. judged=false:
    // no strip had a usable stamp - the picture is missing,
    // never zero-filled.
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
    // invalid and skipped whole). vblank_us is the ASSIGNED
    // refresh (RefreshAssigner above; run 112 removed the
    // internal unwrap - phases judge against it as given, and
    // ambiguous pictures never reach here). boundary carries
    // the assigner's cliff-roll flag into Picture/boundary_pics.
    // refresh_us/front_mode are legacy call-site parameters,
    // ignored since the unwrap moved to the assigner.
    Picture add_picture(double vblank_us, const uint32_t* rows,
                        const uint64_t* done_us, int expected,
                        uint32_t source_height, uint32_t panel_height,
                        double row_time_us, double refresh_us = 16667.0,
                        bool front_mode = true, bool boundary = false) {
        (void)refresh_us;
        (void)front_mode;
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
        pic.boundary = boundary;
        if (boundary) ++boundary_pics;
        for (int i = 0; i < expected; ++i)
            if (have[i]) {
                const double v = ph[i];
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
