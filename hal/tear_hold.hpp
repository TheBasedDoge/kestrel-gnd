#pragma once
// Per-strip hold for too-early TEAR pictures (run105).
//
// Margin = beam_reach(last strip's first row) - whole dec_end,
// beam_reach = vblank + reach_offset, reach_offset = last strip's
// first row scaled to panel rows x row time. The threshold
// therefore depends on strip count/geometry (1 strip: row 0,
// offset 0; 2 strips ~8.4 ms; 4 strips ~11.8 ms at 1080p) - never
// a fixed 12 ms. Margin past reach_offset means the whole picture
// finished before vblank: strip 0 written behind the beam (shows
// next refresh) while bottom rows show in the current refresh
// tail - a split-age picture.
//
// Holds are independent per strip (Alex, run105): strip k >= 1 is
// held at its own feed time iff strip 0 belongs to the next
// refresh and strip k would otherwise show some rows in the
// current refresh - predicted done_k before the beam reaches
// strip k's last row in the current refresh. The last strip is
// the special case last row = bottom, reach = vblank, i.e.
// predicted whole done before vblank. Strip 0 is never held: it
// anchors which refresh the picture belongs to. Each held strip
// releases at vblank; decoders write rows progressively, so a
// held strip's rows land ahead of the next refresh's beam (strip
// 1 at 4 strips: done ~V+3.6 ms, beam reaches its first row
// ~V+4.7 ms, and every row is written before the beam reaches
// it). Current refresh stays the old picture below strip 0; the
// held rows delay one refresh - that is the trade.
//
// Pure decision, host-tested (tools/test/tear_hold_test.cpp). The
// screen owns vblank/period/geometry truth, the joiner owns the
// packet/slot/eta; every guard failing is fail-open per strip to
// today's behaviour (feed now).
#include <cmath>
#include <cstdint>

namespace hal {

struct TearHoldQuery {
    uint64_t now_us = 0;
    uint64_t strip0_done_us = 0;    // 0 = not decoded yet
    uint64_t predicted_done_us = 0; // now + this strip's decode eta
    uint32_t first_row = 0;         // this strip's first source row
    uint32_t last_row = 0;          // this strip's last source row
    uint32_t source_height = 0;
    int strip = 0;                  // k; 0 is never held
    int strips = 0;
    bool front_slot = false;        // picture decoding into scanned buffer
};

struct TearHoldDecision {
    uint64_t release_us = 0;        // 0 = do not hold, feed now
    double split_us = 0;            // current-refresh reach - predicted done
    double reach_last_offset_us = 0;  // vblank -> beam at last row
    double reach_first_offset_us = 0; // vblank -> beam at first row
    double period_us = 0;           // for the joiner's expiry bound
    bool refused_stale_anchor = false;  // eligible shape, no fresh vblank
};

// vblank_us/period_us/row_time_us/panel_height are the screen's;
// tear_live = TEAR front mode live (not gated/degraded/OFF).
inline TearHoldDecision tear_hold_decide(const TearHoldQuery& q,
                                         double vblank_us, double period_us,
                                         double row_time_us,
                                         uint32_t panel_height,
                                         bool tear_live) {
    TearHoldDecision d;
    if (!tear_live || !q.front_slot || q.strips < 2 || q.strip < 1 ||
        q.strip >= q.strips)
        return d;
    if (!q.now_us || !q.strip0_done_us || !q.predicted_done_us) return d;
    if (!q.source_height || !panel_height || !(row_time_us > 0)) return d;
    if (!(vblank_us > double(q.now_us)) || !(period_us > 0)) return d;
    // Strip 0 belongs to the next refresh: done after the previous
    // vblank. Earlier, it could show clean in the current refresh
    // and no strip is held.
    if (double(q.strip0_done_us) <= vblank_us - period_us) return d;
    const double scale = double(panel_height) / double(q.source_height);
    d.reach_first_offset_us = double(q.first_row) * scale * row_time_us;
    d.reach_last_offset_us = double(q.last_row) * scale * row_time_us;
    // Would some rows show in the current refresh? Predicted done
    // before the beam reaches this strip's last row this refresh.
    const double current_reach = vblank_us - period_us + d.reach_last_offset_us;
    d.split_us = current_reach - double(q.predicted_done_us);
    if (d.split_us <= 0) {
        d.split_us = 0;
        d.reach_first_offset_us = d.reach_last_offset_us = 0;
        return d;
    }
    // Release at vblank, not earlier: pre-vblank writes could
    // catch the current refresh tail. Hold age bounded under one
    // period directly.
    const uint64_t release = uint64_t(std::ceil(vblank_us));
    if (release <= q.now_us ||
        double(release - q.now_us) >= period_us) {
        d.split_us = 0;
        d.reach_first_offset_us = d.reach_last_offset_us = 0;
        return d;
    }
    d.release_us = release;
    d.period_us = period_us;
    return d;
}

// Poll timeout while a hold is pending: wake at release, never
// later than the loop's normal timeout, never busy-spin.
inline int tear_hold_poll_ms(uint64_t now_us, uint64_t release_us,
                             int normal_ms) {
    if (!release_us) return normal_ms;
    if (release_us <= now_us) return 1;  // due: next pass, no busy-spin
    const uint64_t ms = (release_us - now_us + 999) / 1000;
    return ms < uint64_t(normal_ms) ? int(ms) : normal_ms;
}

}  // namespace hal
