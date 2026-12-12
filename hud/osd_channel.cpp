// The channel band: what is on every channel, where the link is, and what is
// allowed where you fly. RADIO > Channel unfolds the canopy's right blade along
// the bottom of the picture into it (draw_canopy_ui), so the picture stays in
// view, full size, while the link moves.
//
// One cursor walks AUTO, AUTO HOP and the radio's channels, sorted by frequency. Bars are
// the radio's averaged scan energy now; a tick above a bar is the 30-second
// peak, so a channel that only looks quiet gives itself away. A rail along the
// top of the chart says what the country of SYSTEM > Time Zone allows
// (zones.hpp): OK with its power cap where it is licence-exempt (certified
// equipment), OK - AMATEUR or LICENCE NEEDED in its ITU region's amateur band,
// INDOOR ONLY, NOT ALLOWED. It is an indicator only: any channel can still be
// picked. Busy-ness keeps the bar colours (the theme's data hue, the gallery's
// amber and danger); legality never uses them on the bars, only hatching, grey
// and outlined pills, so no colour means two things.
//
// Keys: left/right walk (and stop at the ends), up jumps to the quietest
// channel the pilot may use, by its peak, down back to the link's. OK moves
// the link there at once. Two automatic modes, on the channels the country of
// SYSTEM > Time Zone allows the pilot at the link's width (20 MHz, 40 while
// it runs 40; power caps stay TX Power's), saved (Ar8030Link::region_auto_apply): AUTO moves the
// link to the quietest of them when it connects and leaves it there; AUTO HOP
// only has the air unit hop by itself on them, wherever it steers. Both are offered only
// then: with no time zone, or nothing allowed, they are greyed out and OK on
// one says why. A channel picked here is FIXED and saved: the link returns
// to it at every link-up.
//
// Cheap to draw and smooth: its shapes go to the GPU in one batch
// (osd_screen.cpp), each channel is judged once a frame, and the printed
// numbers are taken twice a second, so the scan's 14 updates a second do not
// each rasterise new text. The cursor, the LINK marker and the bars glide to
// where they belong.
//
// Laid out in hundredths of the band's width, from its top left.

#include "hud/osd.hpp"
#include "region/rule_label.hpp"
#include "system/gnd/radio.hpp"
#include "hud/hud_theme.hpp"
#include "region/zones.hpp"
#include "base/time_util.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

const float kAmber[3]  = { 0.95f, 0.79f, 0.30f };
const float kDanger[3] = { 0.93f, 0.33f, 0.28f };

// Busy-ness from the radio's averaged scan energy: free, some traffic, busy.
int busy_level(float dbm) { return dbm <= -88.0f ? 0 : (dbm <= -80.0f ? 1 : 2); }

// A channel the radio has not measured reads 0 (Open8030 measures only its
// work list's channels): not the busiest level there is, but unknown.
static bool unmeasured(int dbm) { return dbm == 0; }

const char* kBusyName[3] = { "QUIET", "SOME TRAFFIC", "BUSY" };

using zones::cap_text;   // region/rule_label.hpp, shared with the Ascent's channel page

// Close the gap to the target by 1 - e^(-dt/tau); true while still moving.
bool glide(float& v, float target, float dt, float tau) {
    v += (target - v) * (1.0f - std::exp(-dt / tau));
    if (std::fabs(target - v) < 0.004f) v = target;
    return v != target;
}

}  // namespace

// The link's own width, which is what a channel is judged by.
int OSD::chan_bw_mhz() const {
    const int idx = osd_vars.radio_link.bw_step;
    const int bw = (int)std::lround(atof(gnd::bw_step_label(idx)));
    return bw > 0 ? bw : 20;
}

// The power the air unit sends at, in mW; an AUTO level counts as its cap.
int OSD::chan_tx_mw() const {
    const ar_pwr_level& l = kArPwrLevels[ar_pwr_index(link_view().tx_power_mw)];
    return l.automode ? l.mw - 1 : l.mw;
}

// The two automatic modes' slots come before the channels: the cursor's 0 is
// AUTO, 1 AUTO HOP, kPre + r the r-th channel by frequency.
constexpr int kPre = 2;
const char* const kModeName[kPre] = { "AUTO", "AUTO HOP" };

// How many of the radio's channels AUTO may use where the pilot is (0: AUTO is not offered).
static int auto_channels(const gnd::ScanSample& sc) {
    int k = 0;
    for (int i = 0; i < std::min(std::max(sc.chan_num, 0), 64); i++) k += sc.usable[i] != 0;
    return k;
}

// The mode in force: -1 FIXED (a channel picked, or no automatic mode offered), 0 AUTO, 1 AUTO HOP.
static int chan_mode(const gnd::ScanSample& sc, int auto_n, int chan_hop) {
    return sc.auto_mode && auto_n > 0 ? chan_hop : -1;
}

// The country whose rules apply (-1: no time zone set), and whether any are known for it.
static int rules_country(bool& known) {
    const int cc = zones::selected_country();
    known = zones::has_rules(cc);
    return cc;
}

// The channel the cursor's Up goes to: the lowest 30-second peak among the
// channels the pilot may use (all of them while there are no rules).
int OSD::chan_quietest() const {
    const gnd::ScanSample& sc = osd_vars.chan_scan;
    const int bw = chan_bw_mhz();
    const bool lic = zones::licensed();
    bool known;
    const int cc = rules_country(known);
    int best = -1;
    for (int pass = 0; pass < 2 && best < 0; pass++)
        for (int r = 0; r < chan_order_n_; r++) {
            const int ci = chan_order_[r];
            if (pass == 0 && known &&
                zones::judge(cc, sc.freq_mhz[ci], bw, lic).state != zones::kAllowed) continue;
            if (unmeasured(scan_peak_dbm[ci])) continue;
            if (best < 0 || scan_peak_dbm[ci] < scan_peak_dbm[chan_order_[best]]) best = r;
        }
    return best;
}

// A scan sample from the radio (its event, under osd_mutex).
void OSD::apply_chan_scan(const gnd::ScanSample& sc) {
    osd_vars.chan_scan = sc;
    const int n = std::min(std::max(sc.chan_num, 0), 64);
    // 30 s max-hold per channel: raised at once when a sample is as busy or
    // busier, held for 30 s, then let down to the current level.
    const uint64_t now = get_time_us();
    for (int i = 0; i < n; i++) {
        gnd::hold_scan_peak(scan_peak_dbm[i], scan_peak_ts[i], sc.power_dbm[i], now);
    }
    // Sorted once here, for the drawing and the keys alike.
    for (int i = 0; i < n; i++) chan_order_[i] = i;
    std::sort(chan_order_, chan_order_ + n, [&](int a, int b) { return sc.freq_mhz[a] < sc.freq_mhz[b]; });
    chan_order_n_ = n;
    if (menu_scan_sel > n + kPre - 1) menu_scan_sel = n + kPre - 1;
    if (menu_scan_open) { render_requested = true; hud_wake_.poke(); }
}

// Open the page, on the link's channel.
void OSD::chan_open() {
    menu_scan_open = true;
    menu_scan_sel = 0;
    const int wc = osd_vars.chan_scan.work_chan;
    for (int r = 0; r < chan_order_n_; r++)
        if (chan_order_[r] == wc) menu_scan_sel = r + kPre;
    // Everything is placed at once on the first frame, not glided in from wherever it was.
    chan_cursor_x_ = chan_link_x_ = -1.0f;
    chan_bars_set_ = false;
    chan_shown_us_ = 0;
    chan_anim_us_ = 0;
    parts_.radio.scan_screen(true);   // poll the scan fast while it is open
}

void OSD::chan_close() {
    menu_scan_open = false;
    parts_.radio.scan_screen(false);   // back to slow background polling
}

// A key while the page is open. Called under osd_mutex.
void OSD::chan_key(int key) {
    const bool up    = (key == 'w' || key == 'W' || key == KEY_UP    || key == 0x101);
    const bool down  = (key == 's' || key == 'S' || key == KEY_DOWN  || key == 0x102);
    const bool left  = (key == 'a' || key == 'A' || key == KEY_LEFT  || key == 0x104);
    const bool right = (key == 'd' || key == 'D' || key == KEY_RIGHT || key == 0x103);
    const bool enter = (key == 13 || key == '\n');
    const bool back  = (key == kKeyBack || key == 27 || key == 'm' || key == 'M');
    const gnd::ScanSample& sc = osd_vars.chan_scan;
    const int n = chan_order_n_;

    if (back) { chan_close(); return; }
    if (left)  { if (menu_scan_sel > 0) menu_scan_sel--; return; }
    if (right) { if (menu_scan_sel < n + kPre - 1) menu_scan_sel++; return; }
    if (up)    { const int q = chan_quietest(); if (q >= 0) menu_scan_sel = q + kPre; return; }
    if (down) {
        for (int r = 0; r < n; r++) if (chan_order_[r] == sc.work_chan) menu_scan_sel = r + kPre;
        return;
    }
    if (!enter) return;
    // OK acts at once, no question.
    if (menu_scan_sel < kPre) {
        const int want = menu_scan_sel, auto_n = auto_channels(sc);
        // Not offered without a country, or with nothing allowed there: the
        // line above the chart says why, in the danger colour, for 3 s.
        if (!auto_n) {
            printf("channel page: %s refused - %s\n", kModeName[want],
                   zones::selected_country() < 0 ? "no time zone set" : "no channel allowed");
            chan_auto_refused_us_ = get_time_us();
            return;
        }
        if (chan_mode(sc, auto_n, link_view().chan_hop) == want) return;
        printf("channel page: %s\n", kModeName[want]);
        asked_.hop = parts_.radio.set_channel_auto(want == 1);   // saved; its pick is made now
        if (!sc.auto_mode) {               // from a picked channel: the ground searches again
            menu_ar_hop = true;
            parts_.radio.search_channels();
        }
        return;
    }
    if (menu_scan_sel > n + kPre - 1) return;
    // Whatever the rules say: they are shown, not enforced.
    const int ci = chan_order_[menu_scan_sel - kPre];
    if (ci == sc.work_chan && !sc.auto_mode) return;   // already fixed there
    // Both ends move: the air unit is told over the sky link and the ground
    // retunes to match (Ar8030Link::set_rf_channel). A channel picked here
    // is FIXED, saved: after a start or a lost link the ground searches, then
    // moves the link back here (Ar8030Link::chan_fixed_mhz).
    const int mhz = sc.freq_mhz[ci];
    if (mhz > 0) {
        printf("channel page: moving the link to %d MHz\n", mhz);
        const Ticket t = parts_.radio.set_channel(mhz);   // AUTO HOP off with it
        if (t.seq) asked_.hop = t;
        menu_ar_hop = false;
    }
}

bool OSD::draw_channel_band(int W, int H, float band_x, float band_y, float band_w, float band_hp, float t) {
    if (t <= 0.003f) return false;
    const HudTheme& T = hud_theme_current();
    // What it shows, taken under the lock: the scan arrives on the radio's thread.
    pthread_mutex_lock(&osd_mutex);
    const gnd::ScanSample sc = osd_vars.chan_scan;
    const gnd::LinkStats art = osd_vars.radio_link;
    int order[64], peak[64];
    const int n = chan_order_n_;
    memcpy(order, chan_order_, sizeof(order));
    memcpy(peak, scan_peak_dbm, sizeof(peak));
    int cur = menu_scan_sel;
    const int q = chan_quietest();
    const int bw = chan_bw_mhz();
    bool rules;
    const int cc = rules_country(rules);
    const int auto_n = auto_channels(sc);     // 0: AUTO not offered here
    const int mode = chan_mode(sc, auto_n, link_view().chan_hop);
    pthread_mutex_unlock(&osd_mutex);
    const bool lic = zones::licensed();
    const char* cname = cc >= 0 ? zones::country(cc).name : "";
    if (cur > n + kPre - 1) cur = n + kPre - 1;

    // ---- motion ----
    const uint64_t now_us = get_time_us();
    float dt = chan_anim_us_ ? (float)(now_us - chan_anim_us_) / 1e6f : 1.0f / 60.0f;
    chan_anim_us_ = now_us;
    if (dt < 0.0f) dt = 0.0f;
    if (dt > 1.0f / 30.0f) dt = 1.0f / 30.0f;   // a stall is not a leap
    int link_r = -1;
    for (int r = 0; r < n; r++) if (order[r] == sc.work_chan) link_r = r;
    bool moving = false;
    if (chan_cursor_x_ < 0.0f) chan_cursor_x_ = (float)cur;
    moving |= glide(chan_cursor_x_, (float)cur, dt, 0.055f);
    if (link_r >= 0) {
        if (chan_link_x_ < 0.0f) chan_link_x_ = (float)(link_r + kPre);
        moving |= glide(chan_link_x_, (float)(link_r + kPre), dt, 0.12f);
    }
    for (int r = 0; r < n; r++) {
        const int ci = order[r];
        // An unmeasured channel's bar sinks to the floor (drawn as unknown below).
        const float lv_to = unmeasured(sc.power_dbm[ci]) ? -100.0f : (float)sc.power_dbm[ci];
        const float pk_to = unmeasured(peak[ci]) ? -100.0f : (float)peak[ci];
        if (!chan_bars_set_) { chan_bar_[ci] = lv_to; chan_peak_[ci] = pk_to; continue; }
        moving |= glide(chan_bar_[ci], lv_to, dt, 0.07f);
        moving |= glide(chan_peak_[ci], pk_to, dt, 0.07f);
    }
    chan_bars_set_ = n > 0;
    // The printed numbers, twice a second.
    if (!chan_shown_us_ || now_us - chan_shown_us_ >= 500000) {
        chan_shown_us_ = now_us;
        for (int i = 0; i < 64; i++) { chan_shown_now_[i] = sc.power_dbm[i]; chan_shown_peak_[i] = peak[i]; }
        chan_shown_linked_ = art.state == 2;
        chan_shown_snr_ = (int)std::lround(art.snr);
        chan_shown_mcs_ = ar_mcs_label(art.mcs);
    }

    // Each channel judged once.
    zones::Verdict vd[64];
    for (int r = 0; r < n; r++) vd[r] = zones::judge(cc, sc.freq_mhz[order[r]], bw, lic);

    // Laid out in units of a hundredth of the band's width, from its top left.
    px_begin(W, H, band_x + band_w * 0.5f, band_y + band_hp * 0.5f, 1.0f, t);
    const float c = band_w / 100.0f;
    auto X = [&](float v) { return band_x + v * c; };
    auto Y = [&](float v) { return band_y + v * c; };
    // Text set by its top: the baseline sits 0.87 of the size below.
    auto txt = [&](const char* s, float x, float top, float size, const float* col, int align = 0, float a = 1.0f) {
        return px_text(s, X(x), Y(top + size * 0.87f), size * c, align, col, a) / c;
    };
    const float* busy_col[3] = { T.data, kAmber, kDanger };
    char b[200];
    const int tx = chan_tx_mw();
    const int link_mhz = link_r >= 0 ? sc.freq_mhz[sc.work_chan] : art.tx_freq;
    const float band_h = band_hp / c;     // the band's height, in its own units

    // ---- what the cursor is on, and where the link is ----
    px_fill(X(2.0f), Y(4.2f), 96.0f * c, 0.12f * c, T.text, 0.85f);
    const char* source = "";
    if (cur < kPre) {
        const bool refused = chan_auto_refused_us_ && now_us - chan_auto_refused_us_ < 3000000;
        const float* col = T.text;
        if (cc < 0 || !auto_n) {
            if (cc < 0) snprintf(b, sizeof(b), "%s   -   not available: set SYSTEM > Time Zone first", kModeName[cur]);
            else snprintf(b, sizeof(b), "%s   -   not available: no channel allowed in %s", kModeName[cur], cname);
            col = refused ? kDanger : T.quiet;
        } else {
            if (cur == 0) snprintf(b, sizeof(b), "AUTO   -   %sthe quietest of %d allowed in %s at link-up",
                                   mode == cur ? "" : "OK: ", auto_n, cname);
            else snprintf(b, sizeof(b), "AUTO HOP   -   %sthe air unit hops by itself on %d allowed in %s",
                          mode == cur ? "" : "OK: ", auto_n, cname);
        }
        txt(b, 2.2f, 1.3f, 1.5f, col);
    } else if (n > 0) {
        const int ci = order[cur - kPre];
        const zones::Verdict& v = vd[cur - kPre];
        source = v.note;
        float x = 2.2f;
        snprintf(b, sizeof(b), "%d MHz", sc.freq_mhz[ci]);
        x += txt(b, x, 1.3f, 1.5f, T.text) + 1.4f;
        if (unmeasured(chan_shown_now_[ci])) {
            x += txt("NOT MEASURED", x, 1.55f, 1.15f, T.quiet) + 1.4f;
        } else {
            const int lv = busy_level((float)chan_shown_peak_[ci]);
            snprintf(b, sizeof(b), "%s   %d dBm, 30 s peak %d", kBusyName[lv], chan_shown_now_[ci], chan_shown_peak_[ci]);
            x += txt(b, x, 1.55f, 1.15f, busy_col[lv]) + 1.4f;
        }
        const float* lc = !rules ? T.quiet : v.state == zones::kNotAllowed ? kDanger : v.state == zones::kIndoor ? kAmber :
                          v.state == zones::kLicence ? T.data : T.text;
        if (!rules) snprintf(b, sizeof(b), cc < 0 ? "time zone not set" : "no rules known for %s", cname);
        else if (v.state == zones::kNotAllowed) snprintf(b, sizeof(b), "not allowed in %s", cname);
        else if (v.state == zones::kLicence) snprintf(b, sizeof(b), "needs an amateur licence in %s", cname);
        else if (v.state == zones::kIndoor) snprintf(b, sizeof(b), "indoor only in %s", cname);
        else if (v.amateur) snprintf(b, sizeof(b), "allowed with your amateur licence");
        else if (v.cap_mw > 0) {
            char cb[16]; cap_text(v.cap_mw, cb, sizeof(cb));
            snprintf(b, sizeof(b), tx > v.cap_mw ? "allowed, %s max (TX Power is %d mW)" : "allowed, %s max", cb, tx);
        } else snprintf(b, sizeof(b), "allowed");
        txt(b, x, 1.55f, 1.15f, lc);
    }
    snprintf(b, sizeof(b), "LINK %d MHz  %s   %s", link_mhz, mode >= 0 ? kModeName[mode] : "FIXED",
             cc >= 0 ? zones::country(cc).code : "");
    txt(b, 97.8f, 1.55f, 1.1f, T.quiet, 2);

    // ---- the chart ----
    const float x0 = 2.2f, x1 = 97.8f;
    const float yT = 6.0f + 2.6f, yB = band_h - 4.6f;
    auto Yd = [&](float dbm) { float k = (dbm + 100.0f) / 40.0f; k = std::max(0.0f, std::min(1.0f, k)); return yB - k * (yB - yT); };
    if (n <= 0) txt("SCANNING", (x0 + x1) * 0.5f, (yT + yB) * 0.5f - 1.0f, 2.0f, T.quiet, 1);

    // Slots: AUTO, AUTO HOP, then each band of channels, a gap between bands (a jump of
    // more than 100 MHz starts a new one).
    int band_of[64], nb = 0, band_lo[8], band_hi[8];
    for (int r = 0; r < n; r++) {
        if (r == 0 || (sc.freq_mhz[order[r]] - sc.freq_mhz[order[r - 1]] > 100 && nb < 8)) {
            band_lo[nb] = r; nb++;
        }
        band_of[r] = nb - 1;
        band_hi[nb - 1] = r;
    }
    const float gap = 1.4f, pre_gap = 1.0f;   // pre_gap: between AUTO and HOP, so their names do not run together
    const float units = (float)kPre + pre_gap + (float)n + gap * (float)std::max(nb, 1);
    const float sw = (x1 - x0) / units, bwid = sw * 0.62f;
    auto slot_x = [&](int pos) {   // pos 0: AUTO, 1: AUTO HOP, r + kPre: the r-th channel
        if (pos < kPre || n <= 0) {
            const float p = (float)std::max(0, std::min(pos, kPre - 1));
            return x0 + (p * (1.0f + pre_gap) + 0.5f) * sw;
        }
        const int r = std::min(pos - kPre, n - 1);
        return x0 + ((float)kPre + pre_gap + gap * (float)(band_of[r] + 1) + (float)r + 0.5f) * sw;
    };
    // Between slots, for what glides: across a band's gap too.
    auto slot_xf = [&](float pos) {
        const int i = (int)std::floor(pos);
        const float f = pos - (float)i;
        if (f <= 0.0f || i >= n + kPre - 1) return slot_x(i);
        return slot_x(i) + (slot_x(i + 1) - slot_x(i)) * f;
    };

    // The rule rail along the top of the chart: runs of channels that share a verdict.
    const float ry = 6.0f, rh = 1.7f;
    if (n > 0 && !rules) {
        const float xa = slot_x(kPre) - sw * 0.5f, xb = slot_x(n + kPre - 1) + sw * 0.5f;
        px_frame(X(xa), Y(ry), (xb - xa) * c, rh * c, 0.1f * c, T.quiet, 0.6f);
        if (cc < 0) snprintf(b, sizeof(b), "TIME ZONE NOT SET  -  SYSTEM > TIME ZONE");
        else snprintf(b, sizeof(b), "NO RULES KNOWN FOR %s", cname);
        txt(b, (xa + xb) * 0.5f, ry + 0.4f, 0.85f, kAmber, 1);
    } else if (n > 0) {
        int r = 0;
        while (r < n) {
            const zones::Verdict& v = vd[r];
            int e = r;
            while (e + 1 < n && band_of[e + 1] == band_of[r] && vd[e + 1].state == v.state &&
                   vd[e + 1].cap_mw == v.cap_mw && vd[e + 1].amateur == v.amateur) e++;
            const float xa = slot_x(r + kPre) - sw * 0.5f + 0.08f, xb = slot_x(e + kPre) + sw * 0.5f - 0.08f;
            const float* col = v.state == zones::kNotAllowed ? kDanger : v.state == zones::kIndoor ? kAmber :
                               v.state == zones::kLicence ? T.data : T.quiet;
            if (v.state == zones::kAllowed)
                px_fill(X(xa), Y(ry), (xb - xa) * c, 0.14f * c, v.amateur ? T.data : T.text, 0.45f);
            else
                px_hatch(X(xa), Y(ry), (xb - xa) * c, rh * c, col, 0.42f, 0.55f * c, 0.2f * c);
            if (xb - xa >= 9.0f) {
                // The words are the Ascent's too (region/rule_label.hpp).
                snprintf(b, sizeof(b), "%s", zones::rule_label(v, "  -  ").c_str());
                const float tw = px_text_w(b, 0.8f * c) / c;
                px_fill(X((xa + xb) * 0.5f - tw * 0.5f - 0.35f), Y(ry + 0.2f), (tw + 0.7f) * c, 1.3f * c, T.ground, 1.0f);
                txt(b, (xa + xb) * 0.5f, ry + 0.4f, 0.8f, v.state == zones::kAllowed && v.amateur ? T.data : col, 1);
            }
            r = e + 1;
        }
    }

    // AUTO and AUTO HOP: striped slots of their own, greyed out where not offered.
    for (int k = 0; k < kPre; k++) {
        const float ax = slot_x(k);
        const bool on = mode == k;
        px_hatch(X(ax - bwid * 0.5f), Y(yT), bwid * c, (yB - yT) * c,
                 on ? T.text : T.quiet, on ? 0.45f : auto_n ? 0.2f : 0.08f, 0.6f * c, 0.25f * c);
        txt(k == 0 ? "AUTO" : "HOP", ax, yB + 0.7f, 0.85f, on ? T.text : T.quiet, 1, auto_n ? 1.0f : 0.5f);
    }
    // The bars, from their glided levels.
    for (int r = 0; r < n; r++) {
        const int ci = order[r];
        const float x = slot_x(r + kPre);
        const float lvl = chan_bar_[ci], pk = chan_peak_[ci];
        const float y = Yd(lvl), py_ = Yd(pk);
        const bool banned = rules && vd[r].state == zones::kNotAllowed;
        if (banned) px_hatch(X(x - sw * 0.5f), Y(yT), sw * c, (yB - yT) * c, kDanger, 0.16f, 0.55f * c, 0.2f * c);
        if (unmeasured(sc.power_dbm[ci])) {   // unknown: an outline, no level
            px_frame(X(x - bwid * 0.5f), Y(yB - 2.0f), bwid * c, 2.0f * c, 0.1f * c, T.quiet, 0.5f);
            continue;
        }
        px_fill(X(x - bwid * 0.5f), Y(y), bwid * c, std::max(0.25f, yB - y) * c,
                banned ? T.quiet : busy_col[busy_level(lvl)], banned ? 0.4f : 0.92f);
        if (pk > lvl + 1.0f)
            px_fill(X(x - bwid * 0.5f - 0.08f), Y(py_ - 0.12f), (bwid + 0.16f) * c, 0.24f * c, T.text, banned ? 0.4f : 0.75f);
    }
    // The link's marker, gliding to its channel after a move.
    if (link_r >= 0 && chan_link_x_ >= 0.0f) {
        const float x = slot_xf(chan_link_x_);
        const int ci = order[link_r];
        const float y = std::min(Yd(chan_bar_[ci]), Yd(chan_peak_[ci]));
        px_fill(X(x - bwid * 0.5f - 0.1f), Y(Yd(chan_bar_[ci]) - 0.42f), (bwid + 0.2f) * c, 0.42f * c, T.accent, 1.0f);
        const float lw = px_text_w("LINK", 0.8f * c) / c + 0.8f;
        px_pill("LINK", X(x - lw * 0.5f), Y(y - 2.1f), 0.8f * c, T.accent, T.ground, 1.0f, false);
    }
    // Labels where they are read: band edges, band names, and the cursor's.
    for (int k = 0; k < nb; k++) {
        const int ends[2] = { band_lo[k], band_hi[k] };
        for (int e = 0; e < (ends[0] == ends[1] ? 1 : 2); e++) {
            if (std::fabs((float)(ends[e] + kPre) - chan_cursor_x_) <= 2.5f) continue;
            snprintf(b, sizeof(b), "%d", sc.freq_mhz[order[ends[e]]]);
            txt(b, slot_x(ends[e] + kPre), yB + 0.7f, 0.8f, T.quiet, 1);
        }
        const int lo = sc.freq_mhz[order[band_lo[k]]], hi = sc.freq_mhz[order[band_hi[k]]];
        snprintf(b, sizeof(b), "%.1f GHz", (lo + hi) * 0.5f / 1000.0f);
        txt(b, (slot_x(band_lo[k] + kPre) + slot_x(band_hi[k] + kPre)) * 0.5f, yB + 2.4f, 0.9f, T.quiet, 1);
    }
    // The cursor, gliding.
    {
        const float cx = slot_xf(chan_cursor_x_);
        px_fill(X(cx - sw * 0.62f), Y(yT - 0.5f), sw * 1.24f * c, (yB - yT + 2.5f) * c, T.accent, 0.07f);
        px_frame(X(cx - sw * 0.62f), Y(yT - 0.5f), sw * 1.24f * c, (yB - yT + 2.5f) * c, 0.16f * c, T.accent, 1.0f);
        if (cur >= kPre) {
            snprintf(b, sizeof(b), "%d", sc.freq_mhz[order[cur - kPre]]);
            const float tw = px_text_w(b, 0.95f * c) / c;
            px_fill(X(cx - tw * 0.5f - 0.3f), Y(yB + 0.5f), (tw + 0.6f) * c, 1.3f * c, T.ground, 1.0f);
            txt(b, cx, yB + 0.65f, 0.95f, T.text, 1);
        }
    }
    // Where the cursor's rule comes from, small, at the foot.
    if (source && source[0]) {
        snprintf(b, sizeof(b), "Source: %s", source);
        txt(b, 97.8f, yB + 2.45f, 0.75f, T.quiet, 2);
    }
    px_flush();
    return moving;
}
