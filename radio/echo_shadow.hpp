#pragma once
// Applied-state echo, shadow mode (run114): the air unit stamps
// an 8-byte TLV into strip-0 / whole-picture first-slice extras
// carrying the last recordable command it applied (seq, cmd,
// payload hash) plus Link Fallback rung, failsafe, ByteCap
// profile/scale. This is the ground-side judge: pure state, no
// model/HUD/actuator types, nothing here can move a setting -
// the caller logs transitions and the 5 s summary, that is all.
// Shadow isolation is grep-verifiable: only ar8030_link* files
// (and the host test) include this header, and it includes
// nothing of theirs.
//
// Wire contract (cross-check vs kestrel_air.h on the air side;
// the values must match exactly, neither side may drift alone):
//   KA_CMD_ECHO 0x5f, u8 0/1 enable, capability token echo=1.
//   Echo TLV in slice extras: [0]=8 [1]=0x03 [2]=seq [3]=cmd
//   [4..5]=hash16 LE [6..7]=state u16 LE: bits 0-9 ByteCap
//   scale-250 (scale clamped 250..1000), bits 10-11 Link
//   Fallback rung (0/1/2, 3=off), bit 12 failsafe, bits 13-14
//   ByteCap profile, bit 15 valid.
//   Hash over cmd||payload-as-sent: h=0x811c, per byte
//   h=((h^b)*0x011b)&0xffff. Golden: 0x4c/[0x01]->0x1deb,
//   0x5e/[0x02]->0xfebc (asserted in the host test).
//   Recordable class: queued KA settings 0x40..0x5e except
//   0x4c (Link Fallback, judged by the rung field) and 0x42
//   (log stream). Mirror of the air side's recordable class.
//
// Judging rules that matter:
//  - A channel is judged only on a fresh echo: newest accepted
//    first-slice echo <=500 ms old and cap32 advancing. Stale
//    evidence is UNKNOWN, never MATCH and never DIVERGED;
//    judged timers pause, they do not reset, so divergence
//    time is cumulative across evidence gaps.
//  - DIVERGED is loud on entry; the WIRING FAULT needs >2 s of
//    judged divergence, which inherently requires the mismatch
//    to persist across fresh echoes - one corrupt echo, or a
//    mismatch followed by silence, cannot fault (silence turns
//    UNKNOWN at 500 ms and pauses the timer under 2 s).
//  - PASS on silence is a kill: capability+enabled+pictures
//    flowing with no fresh echo for >2 judged s is a loud
//    UNKNOWN (echo-absent), and capability absent is loud once
//    per link-up. Neither is ever DIVERGED.
//  - Overall state is the worst channel:
//    DIVERGED > UNKNOWN > PENDING > HELD > MATCH.
//  - Channels judge independently of the settings record:
//    LF/ByteCap are judged on a fresh echo even when the
//    settings record is invalid (valid=0) or absent. No
//    settings sent this link is HELD (no expectation), never
//    a permanent UNKNOWN masking LF/ByteCap MATCH. Settings
//    sent but never validly echoed past the ACK budget is
//    DIVERGED settings-not-applied even while valid=0, and
//    valid=0 persisting >2 judged s with pictures flowing is
//    a loud UNKNOWN echo-invalid-persistent once per episode
//    (only when a settings expectation exists).
//  - The first note of a commanded value stamps its clock
//    even when it equals the power-on init (LF OFF / ByteCap
//    profile 0 at link start): a leftover rung/profile on the
//    first fresh echo is PENDING inside the grace, never an
//    instant zero-grace DIVERGED. Tick notes are taken only
//    while linked, so a pre-link tick cannot start the clock.
//  - Capability ordering: lf_cap/bc_cap false is HELD on a
//    fresh-echo mismatch in BOTH directions (commanded OFF
//    with an echo rung, commanded profile 0 with an echo
//    profile) - the air never said it takes the command, so
//    it is never DIVERGED. A matching echo is still MATCH.
//  - Commanded LF OFF with the echo rung != off is a real
//    mismatch: PENDING for a short grace from the first note
//    or the first OFF send of the episode, whichever is
//    later, then DIVERGED (fault past >2 judged s) regardless
//    of LF send recency or the failsafe bit - OFF mode sends
//    nothing periodically, so a stale-send escape would make
//    this mismatch unfaultable. The stale-send UNKNOWN escape
//    is kept only for commanded rung >= 0, where the 1 Hz
//    refresh stopping (link flap) legitimately leaves the air
//    on another rung and must not false-fault.
//  - Grace runs from the SEND, not the tick-note, for both
//    ByteCap and LF rung >= 0: a tick-noted commanded value
//    whose command has not been sent yet (settings queue
//    backlog) is PENDING awaiting-send with no divergence
//    clock. If the send never happens for >3 s while
//    pictures flow it is a loud UNKNOWN bc-not-sent /
//    lf-not-sent, never DIVERGED - the ground queue, not the
//    air, is what is not running. Only the first send of a
//    commanded episode stamps the grace; ack retries and LF
//    refresh sends do not restart it.
//  - Failsafe on a rung mismatch is HELD for at most 2 judged
//    s while ground LF sends are landing (sent within 2 s)
//    and the echo is fresh; past that it is DIVERGED
//    lf-failsafe-uplink (the uplink is not landing). Failsafe
//    with no recent sends (link down) stays HELD, timer
//    paused - stopping sends pauses the budget, it does not
//    reset it. The budget accumulates across failsafe
//    episodes within a link: a brief match or failsafe-clear
//    (<5 judged s of sustained MATCH) resets neither the
//    budget nor the LF divergence timer, so flapping cannot
//    defer the fault forever. Only 5 judged s of sustained
//    MATCH, an air-restart epoch, or a link reset clears
//    them. All of these constants are bench-tunable.
//  - Grace masking (accepted, documented): inside a grace
//    window a mismatch is PENDING, so a mismatch that
//    appears and clears within the grace never diverges and
//    fault latency is grace + >2 judged s. That is the price
//    of not false-diverging on queue backlog; the 5 s
//    summary still shows PENDING. Masking is bounded: grace
//    stamps once per commanded episode (first send), never
//    on refresh/retry, so it cannot be extended indefinitely.
//  - A retry with a fresh seq but the same cmd+hash matches
//    only when the echo advances to the new seq (the air
//    publishes on suppression). If the echo stays on the old
//    seq it is PENDING, then DIVERGED settings-not-applied
//    past the ACK budget: truthful-ish, since the old echo
//    proves the value was applied once, not that the retry
//    landed, and a hash-only match could false-MATCH a stale
//    echo after the record was evicted / a later change lost.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace echo_shadow {

inline constexpr uint8_t kTlvId = 0x03;
inline constexpr uint8_t kTlvLen = 8;
inline constexpr uint8_t kXorTlvId = 0x02;
inline constexpr uint8_t kXorTlvLen = 6;
inline constexpr uint8_t kCmdLinkFallback = 0x4c;
inline constexpr uint8_t kCmdLogStream = 0x42;
inline constexpr uint8_t kCmdByteCap = 0x5e;

// Bench-tunable grace after the first send of a commanded
// rung/profile (refresh/retry sends do not restart it)
// before a mismatch counts as divergence. 1000 ms, not 250:
// a slow settings queue / ring backlog can legitimately
// delay dispatch past 250 ms and false-DIVERGE. Trade-off:
// true divergence is declared up to 750 ms later, so fault
// latency is grace + >2 judged s. PENDING meanwhile.
// Unmeasured until the shadow bench cells run.
inline constexpr uint64_t kLfGraceMs = 1000;  // BENCH-TUNABLE
inline constexpr uint64_t kBcGraceMs = 1000;  // BENCH-TUNABLE
// Commanded-OFF mismatch grace: shorter, from the first note
// or first OFF send of the episode - OFF has no periodic
// send to wait behind.
inline constexpr uint64_t kLfOffGraceMs = 250;  // BENCH-TUNABLE
inline constexpr uint64_t kFreshMs = 500;
inline constexpr uint64_t kAckBudgetMs = 3000;  // 3 sends x 1000 ms
inline constexpr uint64_t kFaultMs = 2000;
inline constexpr uint64_t kAbsenceMs = 2000;
inline constexpr uint64_t kInvalidLoudMs = 2000;    // valid=0 episode
inline constexpr uint64_t kLfFailsafeHeldMs = 2000; // judged HELD cap, BENCH-TUNABLE
inline constexpr uint64_t kLfSendFreshMs = 2000;    // sends "landing"
// Sustained judged MATCH needed to clear the failsafe HELD
// budget + LF divergence timer; briefer match/clear flaps
// accumulate instead of resetting. BENCH-TUNABLE.
inline constexpr uint64_t kLfFailsafeResetMatchMs = 5000;
// Tick-noted commanded value never sent while pictures flow:
// loud UNKNOWN past this, never DIVERGED. BENCH-TUNABLE.
inline constexpr uint64_t kBcNotSentMs = 3000;
inline constexpr uint64_t kLfNotSentMs = 3000;
inline constexpr std::size_t kHistory = 128;    // >= 64 required
inline constexpr int kRestartAdoptPics = 16;    // mirrors kStaleAdopt

inline bool recordable(uint8_t cmd) {
    return cmd >= 0x40 && cmd <= 0x5e && cmd != kCmdLinkFallback &&
           cmd != kCmdLogStream;
}

inline uint16_t hash16(uint8_t cmd, const uint8_t* payload, std::size_t len) {
    uint32_t h = 0x811c;
    h = ((h ^ cmd) * 0x011b) & 0xffff;
    for (std::size_t i = 0; i < len; i++)
        h = ((h ^ payload[i]) * 0x011b) & 0xffff;
    return (uint16_t)h;
}

struct Sample {
    uint8_t seq = 0, cmd = 0;
    uint16_t hash = 0, state = 0;
    bool valid() const { return (state & 0x8000) != 0; }
    int bc_scale() const {
        int s = (int)(state & 0x3ff) + 250;
        return s < 250 ? 250 : s > 1000 ? 1000 : s;
    }
    int lf_rung() const {  // -1 = off (wire 3)
        int r = (state >> 10) & 3;
        return r == 3 ? -1 : r;
    }
    bool failsafe() const { return (state & 0x1000) != 0; }
    int bc_profile() const { return (state >> 13) & 3; }
};

// One extras walk collecting BOTH the echo candidate and the
// XOR TLV: the walk must not break at XOR (the echo may follow
// it) and a malformed echo TLV must never disturb XOR or the
// packet end. First echo wins; later echo TLVs are duplicates.
struct Extras {
    bool have_echo = false;
    Sample echo;
    bool have_xor = false;
    uint32_t xor32 = 0;
    int malformed = 0;   // echo TLV wrong len / truncated TLV
    int dup_echo = 0;    // echo TLV after the first
};

inline Extras parse_extras(const uint8_t* ext, std::size_t len) {
    Extras out;
    std::size_t e = 0;
    bool first_malformed = false;
    while (e + 2 <= len) {
        const uint8_t tlen = ext[e];
        const uint8_t id = ext[e + 1];
        if (tlen < 2) {                      // padding / end
            // A corrupt first length byte can read as padding
            // with real TLVs behind it; all-zero padding cannot.
            if (e == 0)
                for (std::size_t i = 1; i < len; i++)
                    if (ext[i]) { first_malformed = true; break; }
            break;
        }
        if (e + tlen > len) {                // truncated TLV
            out.malformed++;
            if (e == 0) first_malformed = true;
            break;
        }
        const uint8_t* t = ext + e;
        if (id == kTlvId) {
            if (tlen != kTlvLen) {
                out.malformed++;
                if (e == 0) first_malformed = true;
            } else if (out.have_echo) {
                out.dup_echo++;
            } else {
                out.have_echo = true;
                out.echo.seq = t[2];
                out.echo.cmd = t[3];
                out.echo.hash = (uint16_t)(t[4] | (t[5] << 8));
                out.echo.state = (uint16_t)(t[6] | (t[7] << 8));
            }
        } else if (id == kXorTlvId && tlen == kXorTlvLen && !out.have_xor) {
            out.have_xor = true;
            out.xor32 = (uint32_t)t[2] | ((uint32_t)t[3] << 8) |
                        ((uint32_t)t[4] << 16) | ((uint32_t)t[5] << 24);
        }
        e += tlen;
    }
    // A corrupt first TLV length must not bury the XOR TLV:
    // the slice checksum would go unchecked. Bounded resync
    // scan for an XOR TLV (id 0x02 len 6) at a plausible
    // offset - one whose tail is the end of extras, padding,
    // or a TLV chain that walks exactly to the end/padding,
    // so a 06 02 byte pair inside a payload does not count.
    // First plausible candidate wins; malformed counted above
    // exactly as before. The echo is never resync-accepted.
    // Accepted low risk (verifier finding 8): a false XOR
    // candidate whose tail happens to walk plausibly can be
    // accepted, but the slice XOR check is counter-only
    // (xor_bad/xor_checked, no slice drop, no judging), so
    // the worst case is counter pollution on an already
    // corrupt extras walk - never a false echo or divergence.
    if (first_malformed && !out.have_xor && len >= kXorTlvLen) {
        for (std::size_t o = 1; o + kXorTlvLen <= len; o++) {
            if (ext[o] != kXorTlvLen || ext[o + 1] != kXorTlvId)
                continue;
            std::size_t p = o + kXorTlvLen;
            while (p + 2 <= len && ext[p] >= 2 && p + ext[p] <= len)
                p += ext[p];
            if (!(p == len || (p < len && ext[p] < 2))) continue;
            out.have_xor = true;
            out.xor32 = (uint32_t)ext[o + 2] |
                        ((uint32_t)ext[o + 3] << 8) |
                        ((uint32_t)ext[o + 4] << 16) |
                        ((uint32_t)ext[o + 5] << 24);
            break;
        }
    }
    return out;
}

enum class Chan { Match, Held, Pending, Unknown, Diverged };
inline const char* chan_name(Chan c) {
    switch (c) {
        case Chan::Match: return "MATCH";
        case Chan::Held: return "HELD";
        case Chan::Pending: return "PENDING";
        case Chan::Unknown: return "UNKNOWN";
        case Chan::Diverged: return "DIVERGED";
    }
    return "UNKNOWN";
}
inline int chan_rank(Chan c) {  // worst wins
    switch (c) {
        case Chan::Diverged: return 4;
        case Chan::Unknown: return 3;
        case Chan::Pending: return 2;
        case Chan::Held: return 1;
        case Chan::Match: return 0;
    }
    return 3;
}

enum class Channel { Settings, LinkFallback, ByteCap, Overall };
inline const char* channel_name(Channel c) {
    switch (c) {
        case Channel::Settings: return "settings";
        case Channel::LinkFallback: return "link-fallback";
        case Channel::ByteCap: return "byte-cap";
        case Channel::Overall: return "overall";
    }
    return "overall";
}

struct Event {
    enum class Kind { Unknown, Diverged, Recovered, WiringFault } kind;
    Channel channel;
    const char* reason;
    double div_s = 0.0;  // WiringFault: judged divergence seconds
};
struct Events {
    std::array<Event, 6> items{};
    int n = 0;
    void add(Event::Kind k, Channel c, const char* r, double d = 0.0) {
        if (n < (int)items.size()) items[n++] = Event{k, c, r, d};
    }
};

struct TickInput {
    bool debug_on = false;
    bool linked = false;
    bool lf_cap = false;
    bool bc_cap = false;
    int lf_cmd = -1;   // commanded rung, -1 = off
    int bc_cmd = 0;    // commanded ByteCap profile
};

struct Snapshot {
    Chan overall = Chan::Unknown;
    bool cap = false, enabled = false;
    uint64_t pics = 0, echo = 0, dup = 0, stale = 0, malformed = 0;
    uint64_t pics_without_echo = 0;
    double unknown_s = 0.0, div_s = 0.0;  // cumulative judged, per link
    int lf_cmd = -1, lf_echo = -2;        // lf_echo -2 = na
    int lf_fs = -1;                       // failsafe 0/1, -1 = na
    int bc_cmd = 0, bc_echo = -1, bc_scale = -1;  // -1 = na
    int seq = -1, cmd = -1;               // last echo, -1 = na
    int ack_p50 = -1, ack_p99 = -1;       // ms, -1 = na
    int echo_p50 = -1, echo_p99 = -1;
    int age_ms_max = -1;                  // -1 = na
};

class Machine {
public:
    // Link down / new link: everything judged starts over.
    // Capability unknown until INFO judges it.
    void reset_link() { *this = Machine(); }

    Events set_capability(bool known, bool cap, uint64_t now) {
        Events ev;
        const bool was_cap = cap_known_ && cap_;
        const bool was_enabled = enabled_;
        cap_known_ = known;
        cap_ = cap;
        if (was_cap && known && !cap) {
            enabled_ = false;  // never send 0x5f to incapable air
            if (was_enabled)
                ev.add(Event::Kind::Unknown, Channel::Overall,
                       "capability-removed");
            evaluate(now, ev, true);
        }
        return ev;
    }
    bool cap() const { return cap_known_ && cap_; }
    bool cap_known() const { return cap_known_; }
    bool enabled() const { return enabled_; }
    bool has_send(uint8_t seq, uint8_t cmd) const { return find_settings(seq, cmd) != nullptr; }

    void set_enabled(bool en, uint64_t now) {
        if (en == enabled_) return;
        enabled_ = en;
        absence_ms_ = 0;
        absence_loud_ = false;
        invalid_ms_ = 0;
        invalid_loud_ = false;
        // The failsafe HELD budget / LF divergence timer are
        // NOT reset here: toggling Debug must not flap-clear
        // them. Sustained MATCH or link reset only.
        enabled_since_ms_ = now;
        Events sink;
        evaluate(now, sink, true);  // silent state reset, no loud
    }

    // A recordable settings send (caller filters recordable()).
    void record_send(uint8_t seq, uint8_t cmd, uint16_t hash, uint64_t now) {
        Record r;
        r.seq = seq; r.cmd = cmd; r.hash = hash; r.send_ms = now;
        r.kind = Kind::Settings;
        push(r);
        // A resend of the same cmd+value keeps the original
        // outstanding clock: the ACK budget runs from first send.
        if (!(latest_valid_ && !latest_echoed_ && latest_.cmd == cmd &&
              latest_.hash == hash))
            outstanding_since_ms_ = now;
        latest_ = r;
        latest_valid_ = true;
        latest_echoed_ = false;
    }

    // A Link Fallback rung send, recorded for lag stats. Refresh
    // sends of the same rung update last-send only: they must
    // not restart the grace clock or the lag clock, and ring
    // eviction by refreshes must not lose the settings record
    // (latest_ is a copy, outside the ring).
    void record_lf_send(uint8_t seq, int rung, uint16_t hash, uint64_t now) {
        Record r;
        r.seq = seq; r.cmd = kCmdLinkFallback; r.hash = hash;
        r.send_ms = now; r.kind = Kind::LinkFallback; r.lf_rung = rung;
        push(r);
        note_lf_commanded(rung, now, true);
    }

    // First note stamps the commanded clock even when the
    // rung equals the init OFF (link-start leftover rung is
    // PENDING inside the grace, not instant DIVERGED). The
    // first send of the episode re-stamps the grace clock
    // (grace runs from the send); refresh sends of the same
    // rung update last-send only and never restart grace.
    void note_lf_commanded(int rung, uint64_t now, bool sent) {
        if (!lf_noted_ || rung != lf_cmd_) {
            if (rung != lf_cmd_) {
                lf_lag_since_ms_ = now;
                lf_lag_pending_ = true;
            }
            lf_cmd_ = rung;
            lf_noted_ = true;
            lf_cmd_since_ms_ = now;
            lf_grace_since_ms_ = now;
            lf_episode_sent_ = false;
            lf_not_sent_loud_ = false;
        }
        if (sent) {
            lf_last_send_ms_ = now;
            if (!lf_episode_sent_) {
                lf_episode_sent_ = true;
                lf_grace_since_ms_ = now;
                lf_not_sent_loud_ = false;
            }
        }
    }

    // sent=true at the 0x5e send site: the grace clock runs
    // from the first send of the episode, not the tick-note
    // (the settings queue may hold it behind a burst); ack
    // retries do not restart it. A tick-note (sent=false)
    // only starts the awaiting-send clock - including the
    // first note of profile 0 at link start, so a leftover
    // profile is PENDING awaiting the queued OFF send, not
    // an instant zero-grace DIVERGED.
    void note_bc_commanded(int profile, uint64_t now, bool sent = false) {
        if (!bc_noted_ || profile != bc_cmd_) {
            bc_cmd_ = profile;
            bc_noted_ = true;
            bc_cmd_since_ms_ = now;
            bc_episode_sent_ = false;
            bc_not_sent_loud_ = false;
        }
        if (sent && !bc_episode_sent_) {
            bc_episode_sent_ = true;
            bc_grace_since_ms_ = now;
            bc_not_sent_loud_ = false;
        }
    }

    // ACK matched by cmd byte only (the wire's own limit): the
    // newest unacked record of that cmd takes the lag sample.
    void note_ack(uint8_t cmd, uint64_t now) {
        for (std::size_t i = 0; i < hist_n_; i++) {
            Record& r = hist_[(hist_head_ + kHistory - 1 - i) % kHistory];
            if (r.kind == Kind::Settings && r.cmd == cmd && r.ack_ms < 0) {
                r.ack_ms = (int64_t)now;
                if (now >= r.send_ms)
                    sample(ack_lag_, (uint32_t)(now - r.send_ms));
                return;
            }
        }
    }

    void note_parse(int malformed, int dup) {
        malformed_w_ += (uint64_t)malformed;
        dup_w_ += (uint64_t)dup;
    }
    void note_candidate_dropped() { stale_w_++; }  // overwritten/unmatched

    // One sane first-slice picture (strip 0 or whole). The
    // candidate is committed only here: forward pic_seq/cap32
    // dedupe, caller-judged stale/resync excluded. Duplicates
    // and resent pictures are counted, never re-judged.
    Events on_picture(uint16_t pic_seq, uint32_t cap32, bool first_slice,
                      bool stale, bool resync, const Sample* cand,
                      uint64_t now, bool epoch_reset = false) {
        Events ev;
        if (!first_slice) {
            if (cand) malformed_w_++;  // echo off strip 0: protocol break
            return ev;
        }
        if (stale) {
            if (cand) stale_w_++;
            return ev;
        }
        resync_active_ = resync;
        if (have_pic_) {
            const int delta = (int)(int16_t)(pic_seq - last_pic_seq_);
            const int32_t cap_delta = (int32_t)(cap32 - last_cap32_);
            if (delta == 0 && cap_delta == 0) {  // resent picture
                if (cand) dup_w_++;
                return ev;
            }
            if (delta < 0 || cap_delta <= 0) {   // behind: replay/restart
                if (cand) stale_w_++;
                const bool fwd_from_behind =
                    behind_valid_ &&
                    (int)(int16_t)(pic_seq - behind_pic_seq_) > 0 &&
                    (int32_t)(cap32 - behind_cap32_) > 0;
                behind_run_ = fwd_from_behind ? behind_run_ + 1 : 1;
                behind_pic_seq_ = pic_seq;
                behind_cap32_ = cap32;
                behind_valid_ = true;
                if (!epoch_reset && behind_run_ < kRestartAdoptPics)
                    return ev;
                adopt_epoch(now, ev);  // air restarted: new clock/counter
                // fall through, this picture opens the new epoch
            } else if (delta > 600) {
                // Gap too large to be a denominator (outage): one
                // picture, not hundreds without echo.
                pics_w_ += 1;
                if (!cand) pics_without_echo_w_++;
                accept_pic(pic_seq, cap32, now, cap_delta > 0);
                if (cand && !resync) accept_echo(*cand, now, ev);
                else if (cand) stale_w_++;
                return ev;
            } else {
                pics_w_ += (uint64_t)delta;  // pic_seq gaps = denominator
                if (!cand) pics_without_echo_w_ += (uint64_t)delta;
                accept_pic(pic_seq, cap32, now, true);
                if (cand && !resync) accept_echo(*cand, now, ev);
                else if (cand) stale_w_++;
                return ev;
            }
        }
        // First picture of the epoch (or adopted restart picture).
        pics_w_ += 1;
        if (!cand) pics_without_echo_w_++;
        accept_pic(pic_seq, cap32, now, true);
        if (cand && !resync) accept_echo(*cand, now, ev);
        else if (cand) stale_w_++;
        return ev;
    }

    Events tick(const TickInput& in, uint64_t now) {
        Events ev;
        // Commanded-state changes the send sites did not note
        // (capability absent, mode off): 100 ms tick granularity.
        // First note counts even when it equals the init value
        // (LF OFF / ByteCap 0 at link start), but only while
        // linked - a pre-link tick must not start the clocks.
        if (in.linked) {
            if (!lf_noted_ || in.lf_cmd != lf_cmd_)
                note_lf_commanded(in.lf_cmd, now, false);
            if (!bc_noted_ || in.bc_cmd != bc_cmd_)
                note_bc_commanded(in.bc_cmd, now);
        }
        lf_cap_ = in.lf_cap;
        bc_cap_ = in.bc_cap;

        if (in.debug_on && in.linked && cap_known_ && !cap_ &&
            !cap_absent_loud_done_) {
            cap_absent_loud_done_ = true;
            ev.add(Event::Kind::Unknown, Channel::Overall,
                   "no-echo-capability");
        }

        evaluate(now, ev, false);

        uint64_t dt = last_tick_ms_ ? now - last_tick_ms_ : 0;
        if (dt > 250) dt = 250;  // a stalled caller proves nothing
        last_tick_ms_ = now;
        const bool judging = enabled_ && cap() && in.linked &&
                             !resync_active_ && pics_flowing(now);
        if (judging && dt) {
            if (overall_ == Chan::Unknown) unknown_ms_ += dt;
            if (overall_ == Chan::Diverged && fresh_echo(now))
                div_ms_ += dt;
            for (int i = 0; i < 3; i++) {
                if (chan_[i] == Chan::Diverged && fresh_echo(now)) {
                    div_contig_ms_[i] += dt;
                    if (div_contig_ms_[i] > kFaultMs && fault_armed_[i]) {
                        fault_armed_[i] = false;
                        ev.add(Event::Kind::WiringFault, (Channel)i,
                               chan_reason_[i],
                               div_contig_ms_[i] / 1000.0);
                    }
                }
            }
            if (!fresh_echo(now)) {
                absence_ms_ += dt;
                if (absence_ms_ > kAbsenceMs && !absence_loud_) {
                    absence_loud_ = true;
                    ev.add(Event::Kind::Unknown, Channel::Overall,
                           "echo-absent");
                }
            }
            // Failsafe HELD budget: judged time only, and only
            // while sends are landing (eval_lf sets the flag);
            // stale echo / no sends pause it, never reset it.
            if (lf_fs_held_active_ && fresh_echo(now))
                lf_fs_held_ms_ += dt;
            // Sustained MATCH is the only in-link reset of the
            // failsafe budget + LF divergence timer. Judged
            // non-MATCH breaks the sustain (but resets neither
            // budget nor timer); stale echo pauses it.
            if (fresh_echo(now)) {
                if (chan_[1] == Chan::Match) {
                    lf_match_ms_ += dt;
                    if (lf_match_ms_ >= kLfFailsafeResetMatchMs) {
                        lf_fs_held_ms_ = 0;
                        div_contig_ms_[1] = 0;
                        fault_armed_[1] = true;
                    }
                } else {
                    lf_match_ms_ = 0;
                }
                // Commanded value never sent while pictures
                // flow: loud UNKNOWN once per episode (unless
                // this tick's overall transition already
                // emitted it - one loud line, not two).
                auto already = [&ev](const char* r) {
                    for (int i = 0; i < ev.n; i++)
                        if (ev.items[i].kind == Event::Kind::Unknown &&
                            std::strcmp(ev.items[i].reason, r) == 0)
                            return true;
                    return false;
                };
                if (bc_not_sent_active_ && !bc_not_sent_loud_) {
                    bc_not_sent_loud_ = true;
                    if (!already("bc-not-sent"))
                        ev.add(Event::Kind::Unknown, Channel::ByteCap,
                               "bc-not-sent");
                }
                if (lf_not_sent_active_ && !lf_not_sent_loud_) {
                    lf_not_sent_loud_ = true;
                    if (!already("lf-not-sent"))
                        ev.add(Event::Kind::Unknown,
                               Channel::LinkFallback, "lf-not-sent");
                }
            }
            // valid=0 persistence with a settings expectation:
            // loud UNKNOWN once per episode. Judged time with
            // pictures flowing and a fresh (invalid) echo.
            if (fresh_echo(now) && !last_echo_.valid() &&
                latest_valid_) {
                invalid_ms_ += dt;
                if (invalid_ms_ > kInvalidLoudMs && !invalid_loud_) {
                    invalid_loud_ = true;
                    ev.add(Event::Kind::Unknown, Channel::Settings,
                           "echo-invalid-persistent");
                }
            }
        }
        if (have_echo_ && now >= last_echo_ms_) {
            const uint64_t age = now - last_echo_ms_;
            if ((int64_t)age > age_max_w_) age_max_w_ = (int64_t)age;
        }
        return ev;
    }

    Snapshot snapshot_and_reset_window() {
        Snapshot s;
        s.overall = overall_;
        s.cap = cap();
        s.enabled = enabled_;
        s.pics = pics_w_; s.echo = echo_w_; s.dup = dup_w_;
        s.stale = stale_w_; s.malformed = malformed_w_;
        s.pics_without_echo = pics_without_echo_w_;
        s.unknown_s = unknown_ms_ / 1000.0;
        s.div_s = div_ms_ / 1000.0;
        s.lf_cmd = lf_cmd_;
        s.bc_cmd = bc_cmd_;
        if (have_echo_) {
            // LF/ByteCap fields are judged even when the
            // settings record is invalid, so they are reported
            // whenever an echo exists; seq/cmd need valid=1.
            s.lf_echo = last_echo_.lf_rung();
            s.lf_fs = last_echo_.failsafe() ? 1 : 0;
            s.bc_echo = last_echo_.bc_profile();
            s.bc_scale = last_echo_.bc_scale();
            if (last_echo_.valid()) {
                s.seq = last_echo_.seq;
                s.cmd = last_echo_.cmd;
            }
        }
        s.ack_p50 = pct(ack_lag_, 50);
        s.ack_p99 = pct(ack_lag_, 99);
        s.echo_p50 = pct(echo_lag_, 50);
        s.echo_p99 = pct(echo_lag_, 99);
        s.age_ms_max = age_max_w_ < 0 ? -1 : (int)age_max_w_;
        pics_w_ = echo_w_ = dup_w_ = stale_w_ = malformed_w_ = 0;
        pics_without_echo_w_ = 0;
        ack_lag_n_ = echo_lag_n_ = 0;
        age_max_w_ = -1;
        return s;
    }

    Chan overall() const { return overall_; }
    Chan channel(Channel c) const {
        return c == Channel::Overall ? overall_ : chan_[(int)c];
    }

private:
    enum class Kind { Settings, LinkFallback };
    struct Record {
        uint8_t seq = 0, cmd = 0;
        uint16_t hash = 0;
        uint64_t send_ms = 0;
        int64_t ack_ms = -1;
        Kind kind = Kind::Settings;
        int lf_rung = -1;
    };

    void push(const Record& r) {
        hist_[hist_head_] = r;
        hist_head_ = (hist_head_ + 1) % kHistory;
        if (hist_n_ < kHistory) hist_n_++;
    }
    const Record* find_settings(uint8_t seq, uint8_t cmd) const {
        for (std::size_t i = 0; i < hist_n_; i++) {
            const Record& r =
                hist_[(hist_head_ + kHistory - 1 - i) % kHistory];
            if (r.kind == Kind::Settings && r.seq == seq && r.cmd == cmd)
                return &r;
        }
        return nullptr;
    }

    bool pics_flowing(uint64_t now) const {
        return have_pic_ && now >= last_pic_ms_ &&
               now - last_pic_ms_ <= kFreshMs;
    }
    bool fresh_echo(uint64_t now) const {
        return have_echo_ && now >= last_echo_ms_ &&
               now - last_echo_ms_ <= kFreshMs &&
               last_cap_advance_ms_ != 0 && now >= last_cap_advance_ms_ &&
               now - last_cap_advance_ms_ <= kFreshMs;
    }

    void accept_pic(uint16_t pic_seq, uint32_t cap32, uint64_t now,
                    bool cap_advanced) {
        have_pic_ = true;
        last_pic_seq_ = pic_seq;
        last_cap32_ = cap32;
        last_pic_ms_ = now;
        if (cap_advanced) last_cap_advance_ms_ = now;
        behind_valid_ = false;
        behind_run_ = 0;
    }

    void adopt_epoch(uint64_t now, Events& ev) {
        // Air restarted (new capture clock/counter): applied
        // state was lost with it. History stays for lag stats;
        // the settings expectation does not - resends judge anew.
        have_pic_ = false;
        have_echo_ = false;
        latest_valid_ = false;
        latest_echoed_ = false;
        absence_ms_ = 0;
        absence_loud_ = false;
        invalid_ms_ = 0;
        invalid_loud_ = false;
        // New epoch is link-equivalent for the flap budgets,
        // and commanded episodes restart: ByteCap/LF are
        // re-sent on air restart, so awaiting/grace clocks
        // run from here, not from before the restart.
        lf_fs_held_ms_ = 0;
        lf_match_ms_ = 0;
        div_contig_ms_[1] = 0;
        fault_armed_[1] = true;
        if (lf_noted_) {
            lf_cmd_since_ms_ = now;
            lf_grace_since_ms_ = now;
            lf_episode_sent_ = false;
            lf_not_sent_loud_ = false;
        }
        if (bc_noted_) {
            bc_cmd_since_ms_ = now;
            bc_episode_sent_ = false;
            bc_not_sent_loud_ = false;
        }
        enabled_since_ms_ = now;
        if (enabled_ && cap())
            ev.add(Event::Kind::Unknown, Channel::Overall, "air-restart");
        evaluate(now, ev, true);
    }

    void accept_echo(const Sample& s, uint64_t now, Events& ev) {
        echo_w_++;
        last_echo_ = s;
        have_echo_ = true;
        last_echo_ms_ = now;
        absence_ms_ = 0;
        absence_loud_ = false;
        if (s.valid()) {  // valid=0 episode ends
            invalid_ms_ = 0;
            invalid_loud_ = false;
        }
        evaluate(now, ev, false);
    }

    template <std::size_t N>
    void sample(std::array<uint32_t, N>& ring, uint32_t v) {
        // Window lag samples, fixed storage, overwrite oldest.
        if (&ring == &ack_lag_) {
            ack_lag_[ack_lag_n_ % N] = v;
            ack_lag_n_++;
        } else {
            echo_lag_[echo_lag_n_ % N] = v;
            echo_lag_n_++;
        }
    }
    int pct(const std::array<uint32_t, 256>& ring, int p) const {
        const std::size_t total =
            (&ring == &ack_lag_) ? ack_lag_n_ : echo_lag_n_;
        if (!total) return -1;
        const std::size_t n = total < ring.size() ? total : ring.size();
        std::array<uint32_t, 256> v;
        std::copy(ring.begin(), ring.begin() + n, v.begin());
        std::sort(v.begin(), v.begin() + n);
        std::size_t idx = (std::size_t)((p * (int)n + 99) / 100);
        if (idx == 0) idx = 1;
        if (idx > n) idx = n;
        return (int)v[idx - 1];
    }

    void set_chan(int i, Chan c, const char* reason, Events& ev,
                  bool silent) {
        if (c != Chan::Diverged && c != Chan::Unknown && i != 1) {
            // Evidence of not-diverged resets the fault timer;
            // UNKNOWN (no fresh evidence) pauses it, per contract.
            // LF (i==1) is exempt: a brief match/HELD/PENDING
            // flap must not reset its divergence timer - only
            // sustained MATCH (tick), epoch, or link reset does.
            div_contig_ms_[i] = 0;
            fault_armed_[i] = true;
        }
        if (chan_[i] != c) {
            if (c == Chan::Diverged && !silent)
                ev.add(Event::Kind::Diverged, (Channel)i, reason);
            chan_[i] = c;
        }
        chan_reason_[i] = reason;
    }

    void evaluate(uint64_t now, Events& ev, bool silent) {
        Chan want[3];
        const char* reason[3];
        // LF/ByteCap judge on any fresh echo; only the
        // settings channel needs valid=1 (eval_settings).
        const bool judged = enabled_ && cap() && fresh_echo(now);
        if (!judged) {
            const char* r = !cap_known_ ? "capability-unknown"
                            : !cap_     ? "no-echo-capability"
                            : !enabled_ ? "echo-disabled"
                            : !have_echo_ ? "echo-absent"
                                          : "echo-stale";
            lf_fs_held_active_ = false;  // HELD budget pauses
            lf_not_sent_active_ = bc_not_sent_active_ = false;
            // No settings expectation is HELD even unjudged;
            // LF/ByteCap UNKNOWN still carries the overall.
            if (!latest_valid_) {
                want[0] = Chan::Held; reason[0] = "no-settings-sent";
            } else {
                want[0] = Chan::Unknown; reason[0] = r;
            }
            want[1] = Chan::Unknown; reason[1] = r;
            // ByteCap held is truthful even without echo evidence:
            // commanded non-OFF, air never said bytecap=1.
            if (!bc_cap_ && bc_cmd_ != 0) {
                want[2] = Chan::Held; reason[2] = "bytecap-no-capability";
            } else {
                want[2] = Chan::Unknown; reason[2] = r;
            }
        } else {
            eval_settings(now, want[0], reason[0]);
            eval_lf(now, want[1], reason[1]);
            eval_bc(now, want[2], reason[2]);
        }
        for (int i = 0; i < 3; i++) set_chan(i, want[i], reason[i], ev, silent);
        Chan overall = Chan::Match;
        const char* oreason = "echo-match";
        for (int i = 0; i < 3; i++)
            if (chan_rank(chan_[i]) > chan_rank(overall)) {
                overall = chan_[i];
                oreason = chan_reason_[i];
            }
        if (!cap() || !enabled_) {  // never better than UNKNOWN unjudged
            if (chan_rank(overall) < chan_rank(Chan::Unknown)) {
                overall = Chan::Unknown;
                oreason = !cap_known_ ? "capability-unknown"
                          : !cap_     ? "no-echo-capability"
                                      : "echo-disabled";
            }
        }
        if (overall != overall_) {
            if (!silent && enabled_ && cap()) {
                if (overall == Chan::Unknown) {
                    ev.add(Event::Kind::Unknown, Channel::Overall, oreason);
                    // This line is the not-sent loudness; the
                    // tick must not emit a second one.
                    if (std::strcmp(oreason, "bc-not-sent") == 0)
                        bc_not_sent_loud_ = true;
                    if (std::strcmp(oreason, "lf-not-sent") == 0)
                        lf_not_sent_loud_ = true;
                }
                else if ((overall_ == Chan::Unknown ||
                          overall_ == Chan::Diverged) &&
                         overall != Chan::Diverged)
                    ev.add(Event::Kind::Recovered, Channel::Overall, oreason);
            }
            overall_ = overall;
        }
    }

    void eval_settings(uint64_t now, Chan& c, const char*& reason) {
        const Sample& e = last_echo_;
        if (!latest_valid_) {
            // No expectation this link: HELD, so LF/ByteCap
            // MATCH is not masked into permanent UNKNOWN.
            c = Chan::Held; reason = "no-settings-sent";
            return;
        }
        if (!e.valid()) {
            if (latest_echoed_) {
                // Was applied, record now invalid: no evidence
                // either way (loud past 2 judged s, in tick).
                c = Chan::Unknown; reason = "echo-invalid";
            } else if (now >= outstanding_since_ms_ &&
                       now - outstanding_since_ms_ > kAckBudgetMs) {
                c = Chan::Diverged; reason = "settings-not-applied";
            } else {
                c = Chan::Pending; reason = "settings-pending";
            }
            return;
        }
        if (e.seq == latest_.seq && e.cmd == latest_.cmd) {
            if (e.hash == latest_.hash) {
                if (!latest_echoed_) {
                    latest_echoed_ = true;
                    if (now >= latest_.send_ms)
                        sample(echo_lag_, (uint32_t)(now - latest_.send_ms));
                }
                c = Chan::Match; reason = "echo-match";
            } else {
                // Applied seq, wrong value: loud immediately,
                // DIVERGED while it persists across fresh echoes.
                c = Chan::Diverged; reason = "hash-mismatch";
            }
            return;
        }
        // Echo behind the outstanding send (older record, foreign
        // seq from a previous ground session, or seq collision
        // with a different cmd): PENDING inside the ACK budget,
        // DIVERGED past it. A superseded record's hash is never
        // judged - a later seq replaced it.
        if (latest_echoed_) {
            c = Chan::Unknown; reason = "echo-regressed";
            return;
        }
        if (now >= outstanding_since_ms_ &&
            now - outstanding_since_ms_ > kAckBudgetMs) {
            c = Chan::Diverged; reason = "settings-not-applied";
        } else {
            c = Chan::Pending; reason = "settings-pending";
        }
        (void)find_settings(e.seq, e.cmd);  // history is lag evidence
    }

    void eval_lf(uint64_t now, Chan& c, const char*& reason) {
        const int echo_rung = last_echo_.lf_rung();
        lf_fs_held_active_ = false;
        lf_not_sent_active_ = false;
        if (echo_rung == lf_cmd_) {
            // Brief match resets neither the failsafe budget
            // nor the divergence timer (tick: sustained only).
            if (lf_lag_pending_) {
                lf_lag_pending_ = false;
                if (now >= lf_lag_since_ms_)
                    sample(echo_lag_, (uint32_t)(now - lf_lag_since_ms_));
            }
            c = Chan::Match; reason = "echo-match";
            return;
        }
        if (!lf_cap_) {
            // Capability ordering, both directions: commanded
            // OFF with an echo rung is HELD here too, never
            // DIVERGED - the air never said linkfallback=1.
            c = Chan::Held; reason = "lf-no-capability";
            return;
        }
        if (lf_cmd_ < 0) {
            // Commanded OFF, echo rung != off: PENDING for the
            // short grace from the first note / first OFF send
            // of the episode, then DIVERGED regardless of send
            // recency (OFF sends nothing periodically - a
            // stale-send escape here would never fault) and
            // regardless of failsafe.
            if (now >= lf_grace_since_ms_ &&
                now - lf_grace_since_ms_ < kLfOffGraceMs) {
                c = Chan::Pending; reason = "lf-pending";
            } else {
                c = Chan::Diverged; reason = "lf-off-mismatch";
            }
            return;
        }
        if (last_echo_.failsafe()) {
            const bool sends_landing =
                lf_last_send_ms_ && now >= lf_last_send_ms_ &&
                now - lf_last_send_ms_ <= kLfSendFreshMs;
            if (sends_landing && lf_fs_held_ms_ > kLfFailsafeHeldMs) {
                // Sends landing, echo fresh, failsafe persists:
                // the uplink is not landing. Faults via the
                // usual >2 judged s of DIVERGED. The budget
                // accumulated across episodes; brief match /
                // failsafe-clear did not reset it.
                c = Chan::Diverged; reason = "lf-failsafe-uplink";
            } else {
                // HELD at most kLfFailsafeHeldMs of judged time
                // while sends land; with no recent sends (link
                // down / sends stopped) it stays HELD and the
                // budget pauses, never resets.
                c = Chan::Held; reason = "lf-failsafe";
                lf_fs_held_active_ = sends_landing;
            }
            return;
        }
        // Failsafe cleared: budget and divergence timer carry
        // over; only sustained MATCH clears them.
        if (!lf_episode_sent_) {
            // Tick-noted rung whose command was never sent:
            // PENDING awaiting-send, no divergence clock;
            // never sent while pictures flow is loud UNKNOWN.
            if (now >= lf_cmd_since_ms_ &&
                now - lf_cmd_since_ms_ > kLfNotSentMs) {
                c = Chan::Unknown; reason = "lf-not-sent";
                lf_not_sent_active_ = true;
            } else {
                c = Chan::Pending; reason = "lf-awaiting-send";
            }
        } else if (!lf_last_send_ms_ ||
                   now - lf_last_send_ms_ > kLfSendFreshMs) {
            // Commanded rung >= 0 sent, then refresh stopped
            // (link flap): evidence about the air is stale,
            // not divergence. Kept only here - it prevents
            // flap false-faults; OFF above has no such escape.
            c = Chan::Unknown; reason = "lf-send-stale";
        } else if (now >= lf_grace_since_ms_ &&
                   now - lf_grace_since_ms_ < kLfGraceMs) {
            // Grace from the first send of the episode.
            c = Chan::Pending; reason = "lf-pending";
        } else {
            c = Chan::Diverged; reason = "lf-rung-mismatch";
        }
    }

    void eval_bc(uint64_t now, Chan& c, const char*& reason) {
        // Profile judged; scale is log-only, never divergence.
        bc_not_sent_active_ = false;
        if (last_echo_.bc_profile() == bc_cmd_) {
            c = Chan::Match; reason = "echo-match";
            return;
        }
        if (!bc_cap_) {
            // Capability ordering, both directions: commanded
            // profile 0 with an echo profile is HELD here too,
            // never DIVERGED - air never said bytecap=1.
            c = Chan::Held; reason = "bytecap-no-capability";
            return;
        }
        if (!bc_episode_sent_) {
            // Tick-noted profile whose 0x5e was never sent
            // (queue backlog, incl. profile 0 at link start):
            // PENDING awaiting-send, no divergence clock;
            // never sent while pictures flow is loud UNKNOWN.
            if (now >= bc_cmd_since_ms_ &&
                now - bc_cmd_since_ms_ > kBcNotSentMs) {
                c = Chan::Unknown; reason = "bc-not-sent";
                bc_not_sent_active_ = true;
            } else {
                c = Chan::Pending; reason = "bytecap-awaiting-send";
            }
        } else if (now >= bc_grace_since_ms_ &&
                   now - bc_grace_since_ms_ < kBcGraceMs) {
            // Grace from the first send, not the tick-note.
            c = Chan::Pending; reason = "bytecap-pending";
        } else {
            c = Chan::Diverged; reason = "bytecap-profile-mismatch";
        }
    }

    bool cap_known_ = false, cap_ = false, enabled_ = false;
    bool cap_absent_loud_done_ = false;
    uint64_t enabled_since_ms_ = 0;
    bool lf_cap_ = false, bc_cap_ = false;

    std::array<Record, kHistory> hist_{};
    std::size_t hist_head_ = 0, hist_n_ = 0;
    Record latest_{};
    bool latest_valid_ = false, latest_echoed_ = false;
    uint64_t outstanding_since_ms_ = 0;

    int lf_cmd_ = -1;
    bool lf_noted_ = false;        // first note stamps, even OFF
    bool lf_episode_sent_ = false; // first send of this episode
    uint64_t lf_cmd_since_ms_ = 0, lf_last_send_ms_ = 0;
    uint64_t lf_grace_since_ms_ = 0;  // first note, then first send
    uint64_t lf_lag_since_ms_ = 0;
    bool lf_lag_pending_ = false;
    bool lf_not_sent_active_ = false, lf_not_sent_loud_ = false;
    int bc_cmd_ = 0;
    bool bc_noted_ = false;        // first note stamps, even 0
    bool bc_episode_sent_ = false; // first 0x5e send of episode
    uint64_t bc_cmd_since_ms_ = 0;    // awaiting-send clock
    uint64_t bc_grace_since_ms_ = 0;  // first send of episode
    bool bc_not_sent_active_ = false, bc_not_sent_loud_ = false;

    bool have_pic_ = false, resync_active_ = false;
    uint16_t last_pic_seq_ = 0;
    uint32_t last_cap32_ = 0;
    uint64_t last_pic_ms_ = 0, last_cap_advance_ms_ = 0;
    bool behind_valid_ = false;
    uint16_t behind_pic_seq_ = 0;
    uint32_t behind_cap32_ = 0;
    int behind_run_ = 0;

    bool have_echo_ = false;
    Sample last_echo_{};
    uint64_t last_echo_ms_ = 0;

    Chan chan_[3] = {Chan::Unknown, Chan::Unknown, Chan::Unknown};
    const char* chan_reason_[3] = {"capability-unknown",
                                   "capability-unknown",
                                   "capability-unknown"};
    Chan overall_ = Chan::Unknown;
    uint64_t div_contig_ms_[3] = {};
    bool fault_armed_[3] = {true, true, true};
    uint64_t unknown_ms_ = 0, div_ms_ = 0;
    uint64_t absence_ms_ = 0;
    bool absence_loud_ = false;
    uint64_t invalid_ms_ = 0;      // valid=0 judged episode
    bool invalid_loud_ = false;
    uint64_t lf_fs_held_ms_ = 0;   // failsafe HELD judged budget
    bool lf_fs_held_active_ = false;
    uint64_t lf_match_ms_ = 0;     // sustained MATCH sustain clock
    uint64_t last_tick_ms_ = 0;

    uint64_t pics_w_ = 0, echo_w_ = 0, dup_w_ = 0, stale_w_ = 0;
    uint64_t malformed_w_ = 0, pics_without_echo_w_ = 0;
    std::array<uint32_t, 256> ack_lag_{}, echo_lag_{};
    std::size_t ack_lag_n_ = 0, echo_lag_n_ = 0;
    int64_t age_max_w_ = -1;
};

}  // namespace echo_shadow
