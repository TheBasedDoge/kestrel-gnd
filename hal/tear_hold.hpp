#pragma once
// Per-strip hold for too-early TEAR pictures (run105, run106 fix).
//
// The picture's assigned refresh V* is the vblank on the anchor
// grid nearest strip0_done + expected_margin, where
// expected_margin = effective beam target + commit lead (slack is
// measured to vblank-lead, so a picture on target has
// V* - strip0_done = expected_margin). e0 = (V* - strip0_done) -
// expected_margin, in [-P/2, P/2); the tie at exactly P/2 from
// expectation resolves to e0 = -P/2 (the earlier grid point).
// e0 > 0: strip 0 landed early against its assigned refresh - an
// excursion. e0 <= 0: on target or late; its strips belong to
// refreshes the beam is already in or past, and holding them to
// V* (run105's next-vblank-after-now) delayed late pictures a
// whole extra refresh. Those refuse as refused_late, counted
// apart in the joiner log.
//
// Holds are independent per strip: strip k >= 1 is held at its
// own feed time iff e0 > 0, now < V*, and strip k would
// otherwise show some rows in the previous refresh - predicted
// done_k before the beam reaches strip k's last row in refresh
// V*-P (split). Strip 0 is never held: it anchors which refresh
// the picture belongs to. Each held strip releases at V*;
// decoders write rows progressively, so a held strip's rows land
// ahead of the assigned refresh's beam. The previous refresh
// stays the old picture below strip 0; the held rows delay one
// refresh - that is the trade.
//
// Per-strip lateness e_k = (V* - expected_margin +
// expected_offset_k) - predicted_done_k (positive = early vs
// expectation) is logged, never gated on: at Phase +8
// (expected_margin 14 ms) a strip 2 ms late against expectation
// still splits, and holding it is correct. The explicit late
// guard is phase_k > 0 in the assigned refresh:
// predicted_done_k < V* + reach_first_offset_k, else
// refused_late. Split already implies it with margin: split
// gives predicted_done_k < V*-P+reach_last_offset_k, so the
// beam's first-row reach in V* minus predicted_done_k exceeds
// P - (reach_last - reach_first), the period less this strip's
// height in time - the strip is that far ahead of the beam in
// its assigned refresh. The guard stays as the direct statement
// (and covers geometry where reach offsets could exceed a
// period).
//
// Pure decision, host-tested (tools/test/tear_hold_test.cpp). The
// screen owns anchor/period/geometry/expected-margin truth and
// anchor freshness, the joiner owns packet/slot/eta/expected
// offset; every guard failing is fail-open per strip to today's
// behaviour (feed now).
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
    // Screen-owned: effective beam target + commit lead (see
    // above). 0 = unknown, fail-open. No hardcoded target here:
    // Phase/Late move it and the decision must follow.
    double expected_margin_us = 0;
    // Joiner-owned: expected strip0_done -> strip k done offset
    // (k * span_ewma / (n-1)). 0 = unknown (no span samples);
    // e_k then stays 0. Log-only either way.
    double expected_offset_us = 0;
};

struct TearHoldDecision {
    uint64_t release_us = 0;        // 0 = do not hold, feed now
    double assigned_vblank_us = 0;  // V*, when computed
    double e0_us = 0;               // strip-0 earliness vs expectation
    double e_k_us = 0;              // this strip's, when offset known
    double split_us = 0;            // prev-refresh reach - predicted done
    double reach_last_offset_us = 0;  // vblank -> beam at last row
    double reach_first_offset_us = 0; // vblank -> beam at first row
    double period_us = 0;           // set iff e0 was computed (joiner
                                    // expiry bound + e0 stats gate)
    bool refused_late = false;      // eligible shape, picture/strip late
    bool refused_toggle = false;    // eligible shape, hold switched off
    bool refused_stale_anchor = false;  // eligible shape, no fresh vblank
};

// anchor_us/period_us/row_time_us/panel_height are the screen's
// (anchor = a grid vblank, freshness judged by the screen);
// tear_live = TEAR front mode live (not gated/degraded/OFF);
// enabled = the tear-hold toggle.
inline TearHoldDecision tear_hold_decide(const TearHoldQuery& q,
                                         double anchor_us, double period_us,
                                         double row_time_us,
                                         uint32_t panel_height,
                                         bool tear_live,
                                         bool enabled = true) {
    TearHoldDecision d;
    if (!tear_live || !q.front_slot || q.strips < 2 || q.strip < 1 ||
        q.strip >= q.strips)
        return d;
    if (!q.now_us || !q.strip0_done_us || !q.predicted_done_us) return d;
    if (q.now_us < q.strip0_done_us || q.predicted_done_us < q.now_us)
        return d;
    if (!q.source_height || !panel_height || q.first_row > q.last_row ||
        q.last_row >= q.source_height)
        return d;
    if (!std::isfinite(anchor_us) || !(anchor_us > 0) ||
        !std::isfinite(period_us) || !(period_us > 0) ||
        !std::isfinite(row_time_us) || !(row_time_us > 0) ||
        !std::isfinite(q.expected_margin_us) ||
        !(q.expected_margin_us > 0))
        return d;
    if (!enabled) {
        d.refused_toggle = true;
        return d;
    }
    // Assigned refresh: grid point nearest strip0_done +
    // expected_margin, e0 in [-P/2, P/2) (ceil(x - 1/2) puts
    // the exact tie at e0 = -P/2, the earlier grid point).
    const double want = double(q.strip0_done_us) + q.expected_margin_us;
    const double n = std::ceil((want - anchor_us) / period_us - 0.5);
    const double vstar = anchor_us + n * period_us;
    d.assigned_vblank_us = vstar;
    d.e0_us = (vstar - double(q.strip0_done_us)) - q.expected_margin_us;
    d.period_us = period_us;
    const double scale = double(panel_height) / double(q.source_height);
    d.reach_first_offset_us = double(q.first_row) * scale * row_time_us;
    d.reach_last_offset_us = double(q.last_row) * scale * row_time_us;
    if (std::isfinite(q.expected_offset_us) && q.expected_offset_us > 0)
        d.e_k_us = (vstar - q.expected_margin_us + q.expected_offset_us) -
                   double(q.predicted_done_us);
    // Would some rows show in the previous refresh? Predicted
    // done before the beam reaches this strip's last row there.
    d.split_us = vstar - period_us + d.reach_last_offset_us -
                 double(q.predicted_done_us);
    // Late picture (e0 <= 0) or strip fed at/past its assigned
    // refresh: holding would delay it a refresh it does not
    // belong to. Refused loud, apart from no-split.
    if (d.e0_us <= 0 || double(q.now_us) >= vstar) {
        d.refused_late = true;
        return d;
    }
    // Individually late strip: beam already past its first row
    // in the assigned refresh (phase_k <= 0). Split implies
    // this cannot happen at panel geometry (proof above); the
    // direct guard keeps it refused if geometry ever says
    // otherwise.
    if (double(q.predicted_done_us) >= vstar + d.reach_first_offset_us) {
        d.refused_late = true;
        return d;
    }
    if (d.split_us <= 0) return d;  // no rows in previous refresh
    // Release at V*, not earlier: pre-vblank writes could catch
    // the previous refresh tail. now < V* above, so the hold is
    // positive; its length is bounded by expected_margin + P/2
    // from strip0_done (Phase +8 holds can exceed one period -
    // that is the assigned refresh, not an error).
    d.release_us = uint64_t(std::ceil(vstar));
    return d;
}

// Microsecond release timer (run106): the strips loop's poll set
// is already fd-based (wake eventfd + decoder fds), so a
// timerfd armed at the nearest hold release joins the set
// directly - abstime on CLOCK_MONOTONIC, the same clock
// get_time_us reads, no relative-timeout recomputation after
// other wakes. ppoll would need the timeout rebuilt every pass
// and still wakes only through the same poll. Pure arming
// computation, host-tested at us boundaries: no release or a
// due release disarms (due = the loop feeds it this pass; if
// the decoder cannot take it yet, decoder events and the normal
// poll timeout bound the wait - no busy-spin).
struct TearHoldTimer {
    bool arm = false;
    bool due = false;
    uint64_t abstime_us = 0;  // valid when arm
};

inline TearHoldTimer tear_hold_timer(uint64_t now_us, uint64_t release_us) {
    TearHoldTimer t;
    if (!release_us) return t;
    if (release_us <= now_us) {
        t.due = true;
        return t;
    }
    t.arm = true;
    t.abstime_us = release_us;
    return t;
}

}  // namespace hal
