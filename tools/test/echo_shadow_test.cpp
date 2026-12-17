// Host test of the applied-state echo shadow judge
// (radio/echo_shadow.hpp, run114): golden hash vectors, extras
// walk (echo+XOR, malformed/dup/truncated, corrupt-length XOR
// resync), per-channel divergence states, judged-time fault
// persistence (one corrupt echo cannot fault),
// absence/capability loudness, pic dedupe, seq/cap wrap,
// restart collision/adoption, LF refresh eviction, and the
// verifier timelines: LF OFF mismatch faulting with no sends,
// failsafe HELD budget, 1000 ms slow-queue grace, valid=0 /
// no-settings channel independence, fresh-seq retry, and
// round-2: P1/P1b/P2 link-start OFF/0 grace, no-capability
// HELD both directions, failsafe flap accumulation (brief
// match/clear resets nothing, sustained MATCH does),
// pause-by-stopping-sends, P3 bc-not-sent / lf-not-sent.
#include <cstdio>
#include <cstring>

#include "radio/echo_shadow.hpp"

using namespace echo_shadow;

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static Sample mk(uint8_t seq, uint8_t cmd, uint16_t hash, int lf_rung = -1,
                 int bc_profile = 0, int scale = 500, bool failsafe = false,
                 bool valid = true) {
    Sample s;
    s.seq = seq; s.cmd = cmd; s.hash = hash;
    const int rung_wire = lf_rung < 0 ? 3 : lf_rung;
    s.state = (uint16_t)(((scale - 250) & 0x3ff) | (rung_wire << 10) |
                         (failsafe ? 0x1000 : 0) | (bc_profile << 13) |
                         (valid ? 0x8000 : 0));
    return s;
}

static int count_kind(const Events& ev, Event::Kind k, const char* reason = nullptr) {
    int n = 0;
    for (int i = 0; i < ev.n; i++)
        if (ev.items[i].kind == k &&
            (!reason || std::strcmp(ev.items[i].reason, reason) == 0))
            n++;
    return n;
}

struct Rig {
    Machine m;
    TickInput in;
    uint64_t t = 1000;
    uint16_t pic = 100;
    uint32_t cap = 1000000;
    Rig() {
        in.debug_on = true;
        in.linked = true;
        in.lf_cap = true;
        in.bc_cap = true;
        in.lf_cmd = -1;
        in.bc_cmd = 0;
        m.set_capability(true, true, t);
        m.set_enabled(true, t);
        m.tick(in, t);
    }
    Events feed(const Sample& s, uint64_t dt = 16) {
        t += dt; pic++; cap += 16667;
        Events ev = m.on_picture(pic, cap, true, false, false, &s, t);
        Events tk = m.tick(in, t);
        for (int i = 0; i < tk.n; i++) ev.add(tk.items[i].kind, tk.items[i].channel,
                                              tk.items[i].reason, tk.items[i].div_s);
        return ev;
    }
    Events feed_noecho(uint64_t dt = 16) {
        t += dt; pic++; cap += 16667;
        Events ev = m.on_picture(pic, cap, true, false, false, nullptr, t);
        Events tk = m.tick(in, t);
        for (int i = 0; i < tk.n; i++) ev.add(tk.items[i].kind, tk.items[i].channel,
                                              tk.items[i].reason, tk.items[i].div_s);
        return ev;
    }
    // A matching baseline: one settings send echoed back.
    void baseline() {
        const uint8_t p[1] = {0};
        m.record_send(10, 0x5e, hash16(0x5e, p, 1), t);
        feed(mk(10, 0x5e, hash16(0x5e, p, 1)));
    }
};

int main() {
    // Golden hash vectors + recordable class.
    const uint8_t one[1] = {0x01}, two[1] = {0x02};
    CHECK(hash16(0x4c, one, 1) == 0x1deb);
    CHECK(hash16(0x5e, two, 1) == 0xfebc);
    CHECK(recordable(0x40) && recordable(0x5e) && recordable(0x57) &&
          recordable(0x5a));
    CHECK(!recordable(0x4c) && !recordable(0x42) && !recordable(0x5f) &&
          !recordable(0x3f));

    // Extras walk: echo before XOR, echo after XOR (no break),
    // malformed echo length, truncated TLV, duplicate echo.
    {
        const uint8_t ext[] = {8, 0x03, 7, 0x5e, 0xbc, 0xfe, 0xfa, 0x8c,
                               6, 0x02, 0x11, 0x22, 0x33, 0x44};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(ex.have_echo && ex.echo.seq == 7 && ex.echo.cmd == 0x5e &&
              ex.echo.hash == 0xfebc);
        CHECK(ex.have_xor && ex.xor32 == 0x44332211u);
        CHECK(ex.malformed == 0 && ex.dup_echo == 0);
        CHECK(ex.echo.valid() && ex.echo.lf_rung() == -1 &&
              ex.echo.bc_profile() == 0);
    }
    {
        const uint8_t ext[] = {6, 0x02, 1, 0, 0, 0,
                               8, 0x03, 9, 0x40, 1, 2, 3, 0x80};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(ex.have_xor && ex.have_echo && ex.echo.seq == 9);
    }
    {
        // Malformed echo (len 7) skipped; XOR after it still found.
        const uint8_t ext[] = {7, 0x03, 1, 2, 3, 4, 5,
                               6, 0x02, 0xaa, 0, 0, 0};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(!ex.have_echo && ex.malformed == 1);
        CHECK(ex.have_xor && ex.xor32 == 0xaa);
    }
    {
        // Truncated echo after XOR: XOR preserved, malformed counted.
        const uint8_t ext[] = {6, 0x02, 0xbb, 0, 0, 0, 8, 0x03, 1, 2};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(ex.have_xor && ex.xor32 == 0xbb);
        CHECK(!ex.have_echo && ex.malformed == 1);
    }
    {
        // Duplicate echo: first wins.
        const uint8_t ext[] = {8, 0x03, 7, 0x5e, 0, 0, 0, 0x80,
                               8, 0x03, 8, 0x5e, 0, 0, 0, 0x80};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(ex.have_echo && ex.echo.seq == 7 && ex.dup_echo == 1);
    }
    {
        // Corrupt-length timeline (huge first len): the walk
        // truncates at the echo TLV, but the XOR TLV behind it
        // is resync-found so the slice checksum still checks.
        const uint8_t ext[] = {0x40, 0x03, 7, 0x5e, 0xbc, 0xfe, 0xfa, 0x8c,
                               6, 0x02, 0x11, 0x22, 0x33, 0x44};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(!ex.have_echo && ex.malformed == 1);
        CHECK(ex.have_xor && ex.xor32 == 0x44332211u);
    }
    {
        // Corrupt-length timeline (small first len): the walk
        // misaligns into the echo payload and truncates there
        // (malformed counted as before, twice); resync still
        // finds the XOR at its real offset.
        const uint8_t ext[] = {4, 0x03, 7, 0x5e, 0xbc, 0xfe, 0xfa, 0x8c,
                               6, 0x02, 0xaa, 0xbb, 0xcc, 0xdd};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(!ex.have_echo && ex.malformed == 2);
        CHECK(ex.have_xor && ex.xor32 == 0xddccbbaau);
    }
    {
        // Corrupt-length timeline (false pattern): a 06 02 pair
        // inside the payload whose tail does not walk to the
        // end of extras is not a plausible XOR TLV.
        const uint8_t ext[] = {0x40, 0x03, 6, 0x02, 1, 2, 3, 4, 9, 9, 9};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(!ex.have_echo && ex.malformed == 1 && !ex.have_xor);
    }
    {
        // Corrupt-length timeline (len reads as padding): real
        // TLVs behind a zeroed first length byte; XOR resyncs,
        // padding itself counts no malformed (as before).
        const uint8_t ext[] = {0, 0x03, 7, 0x5e, 0xbc, 0xfe, 0xfa, 0x8c,
                               6, 0x02, 0x55, 0, 0, 0};
        Extras ex = parse_extras(ext, sizeof ext);
        CHECK(!ex.have_echo && ex.malformed == 0);
        CHECK(ex.have_xor && ex.xor32 == 0x55);
    }

    // Match flow + lag snapshot.
    {
        Rig r;
        const uint8_t p[1] = {2};
        r.m.note_bc_commanded(2, r.t);
        r.in.bc_cmd = 2;
        r.m.record_send(10, 0x5e, hash16(0x5e, p, 1), r.t);
        r.t += 30;
        r.m.note_ack(0x5e, r.t);
        Events ev = r.feed(mk(10, 0x5e, hash16(0x5e, p, 1), -1, 2), 20);
        CHECK(r.m.overall() == Chan::Match);
        CHECK(count_kind(ev, Event::Kind::Recovered) == 1);
        Snapshot s = r.m.snapshot_and_reset_window();
        CHECK(s.pics == 1 && s.echo == 1 && s.seq == 10 && s.cmd == 0x5e);
        CHECK(s.ack_p50 == 30 && s.echo_p50 == 50);
        CHECK(s.bc_echo == 2 && s.bc_scale == 500 && s.lf_echo == -1);
        CHECK(s.lf_fs == 0);
    }

    // Hash mismatch: loud immediately; a single corrupt echo
    // recovers and can never fault.
    {
        Rig r;
        r.baseline();
        CHECK(r.m.overall() == Chan::Match);
        const uint8_t p[1] = {0};
        Events ev = r.feed(mk(10, 0x5e, (uint16_t)(hash16(0x5e, p, 1) ^ 1)));
        CHECK(r.m.overall() == Chan::Diverged);
        CHECK(count_kind(ev, Event::Kind::Diverged, "hash-mismatch") == 1);
        ev = r.feed(mk(10, 0x5e, hash16(0x5e, p, 1)));
        CHECK(r.m.overall() == Chan::Match);
        CHECK(count_kind(ev, Event::Kind::Recovered) == 1);
        int faults = 0;
        for (int i = 0; i < 40; i++)
            faults += count_kind(r.feed(mk(10, 0x5e, hash16(0x5e, p, 1)), 100),
                                 Event::Kind::WiringFault);
        CHECK(faults == 0);
    }

    // Persistent hash mismatch across fresh echoes faults once.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t bad = (uint16_t)(hash16(0x5e, p, 1) ^ 1);
        int faults = 0, diverged = 0;
        for (int i = 0; i < 40; i++) {
            Events ev = r.feed(mk(10, 0x5e, bad), 100);
            faults += count_kind(ev, Event::Kind::WiringFault);
            diverged += count_kind(ev, Event::Kind::Diverged);
        }
        CHECK(diverged == 1);
        CHECK(faults == 1);
        Snapshot s = r.m.snapshot_and_reset_window();
        CHECK(s.div_s > 2.0);
    }

    // Behind outstanding: PENDING inside ACK budget, DIVERGED
    // past it. Superseded record's hash never alarms.
    {
        Rig r;
        const uint8_t p[1] = {1};
        r.m.record_send(10, 0x44, hash16(0x44, p, 1), r.t);
        Events ev = r.feed(mk(9, 0x44, 0x1234), 100);
        CHECK(r.m.channel(Channel::Settings) == Chan::Pending);
        CHECK(count_kind(ev, Event::Kind::Diverged) == 0);
        // Supersede with a later seq; echo of seq 10 with a wrong
        // hash is behind, not a hash alarm.
        r.m.record_send(11, 0x44, hash16(0x44, p, 1), r.t);
        ev = r.feed(mk(10, 0x44, 0x9999), 100);
        CHECK(r.m.channel(Channel::Settings) == Chan::Pending);
        CHECK(count_kind(ev, Event::Kind::Diverged) == 0);
        int diverged = 0;
        for (int i = 0; i < 40; i++)
            diverged += count_kind(r.feed(mk(10, 0x44, 0x9999), 100),
                                   Event::Kind::Diverged,
                                   "settings-not-applied");
        CHECK(diverged == 1);
        CHECK(r.m.channel(Channel::Settings) == Chan::Diverged);
    }

    // Restart collision: same seq, different cmd (previous
    // ground session) is foreign/pending, not hash mismatch.
    {
        Rig r;
        const uint8_t p[1] = {1};
        r.m.record_send(5, 0x44, hash16(0x44, p, 1), r.t);
        Events ev = r.feed(mk(5, 0x46, 0x7777), 50);
        CHECK(r.m.channel(Channel::Settings) == Chan::Pending);
        CHECK(count_kind(ev, Event::Kind::Diverged) == 0);
        ev = r.feed(mk(5, 0x44, hash16(0x44, p, 1)), 50);
        CHECK(r.m.channel(Channel::Settings) == Chan::Match);
    }

    // Link Fallback slow-queue backlog timeline: mismatch is
    // PENDING through the 1000 ms grace (still PENDING at
    // 900 ms, where 250 ms false-diverged), DIVERGED past it;
    // then failsafe HELD, off match, stale-send UNKNOWN.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        r.feed(mk(10, 0x5e, h, 0), 900);   // inside grace
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Pending);
        Events ev = r.feed(mk(10, 0x5e, h, 0), 200);  // past grace
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
        CHECK(count_kind(ev, Event::Kind::Diverged, "lf-rung-mismatch") == 1);
        r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100);  // failsafe
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
        r.feed(mk(10, 0x5e, h, 1), 100);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        // Commanded off, echo off: MATCH.
        r.in.lf_cmd = -1;
        r.m.record_lf_send(21, -1, hash16(0x4c, p, 1), r.t);
        r.feed(mk(10, 0x5e, h, -1), 100);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        // LF analog of the BC not-sent timeline: rung 2
        // tick-noted but never sent. PENDING awaiting-send
        // with no divergence clock, then loud UNKNOWN
        // lf-not-sent past 3 s while pictures flow, never
        // DIVERGED. When the send finally lands, grace runs
        // from the send: PENDING, then DIVERGED past it.
        r.in.lf_cmd = 2;
        r.m.note_lf_commanded(2, r.t, false);
        int not_sent = 0, diverged2 = 0;
        for (int i = 0; i < 10; i++) {
            Events e2 = r.feed(mk(10, 0x5e, h, 0), 100);
            not_sent += count_kind(e2, Event::Kind::Unknown,
                                   "lf-not-sent");
            diverged2 += count_kind(e2, Event::Kind::Diverged);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Pending);
        for (int i = 0; i < 25; i++) {
            Events e2 = r.feed(mk(10, 0x5e, h, 0), 100);
            not_sent += count_kind(e2, Event::Kind::Unknown,
                                   "lf-not-sent");
            diverged2 += count_kind(e2, Event::Kind::Diverged);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Unknown);
        CHECK(not_sent == 1 && diverged2 == 0);
        r.m.record_lf_send(22, 2, hash16(0x4c, two, 1), r.t);
        r.feed(mk(10, 0x5e, h, 0), 900);  // grace from the send
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Pending);
        r.feed(mk(10, 0x5e, h, 0), 200);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
    }

    // LF refresh: does not restart grace; ring eviction by
    // refreshes does not lose the settings expectation.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        r.t += 200;
        for (int i = 0; i < 200; i++)
            r.m.record_lf_send((uint8_t)(21 + i), 1, hash16(0x4c, one, 1), r.t);
        r.feed(mk(10, 0x5e, h, 0), 100);  // 300 ms after change
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Pending);
        // 1100 ms after the change (900 after the refreshes):
        // DIVERGED proves refreshes did not restart the grace.
        r.feed(mk(10, 0x5e, h, 0), 800);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
        CHECK(r.m.channel(Channel::Settings) == Chan::Match);
    }

    // ByteCap slow-queue backlog timeline: cap absent +
    // non-OFF = HELD; tick-noted profile awaiting its queued
    // send is PENDING with no divergence clock even past
    // 1000 ms from the note; grace runs from the first send
    // (ack retry does not restart it), DIVERGED past grace;
    // scale is log-only.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.bc_cap = false;
        r.in.bc_cmd = 2;
        r.m.note_bc_commanded(2, r.t);  // tick-note, not sent
        r.feed(mk(10, 0x5e, h, -1, 0), 100);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Held);
        r.in.bc_cap = true;
        r.feed(mk(10, 0x5e, h, -1, 0), 1400);  // 1.5 s, unsent
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        r.m.note_bc_commanded(2, r.t, true);   // send lands
        r.feed(mk(10, 0x5e, h, -1, 0), 900);   // in grace
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        r.m.note_bc_commanded(2, r.t, true);   // ack retry
        r.feed(mk(10, 0x5e, h, -1, 0), 200);   // past grace
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Diverged);
        r.feed(mk(10, 0x5e, h, -1, 2, 250), 100);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Match);
        r.feed(mk(10, 0x5e, h, -1, 2, 1000), 100);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Match);
    }

    // Absence: pics flowing, zero echo >2 judged s = loud
    // UNKNOWN once per episode, never DIVERGED.
    {
        Rig r;
        int absent = 0, diverged = 0;
        for (int i = 0; i < 40; i++) {
            Events ev = r.feed_noecho(100);
            absent += count_kind(ev, Event::Kind::Unknown, "echo-absent");
            diverged += count_kind(ev, Event::Kind::Diverged);
        }
        CHECK(absent == 1);
        CHECK(diverged == 0);
        CHECK(r.m.overall() == Chan::Unknown);
        Snapshot s = r.m.snapshot_and_reset_window();
        CHECK(s.pics == 40 && s.echo == 0 && s.unknown_s > 2.0);
        CHECK(s.seq == -1 && s.lf_echo == -2 && s.ack_p50 == -1);
        CHECK(s.lf_fs == -1);  // no echo ever: failsafe na
    }

    // Capability absent: loud once per link-up, never DIVERGED;
    // capability removed is loud UNKNOWN.
    {
        Machine m;
        TickInput in;
        in.debug_on = true; in.linked = true;
        in.lf_cap = in.bc_cap = true;
        m.set_capability(true, false, 1000);
        int loud = 0, diverged = 0;
        for (int i = 0; i < 10; i++) {
            Events ev = m.tick(in, 1000 + i * 100);
            loud += count_kind(ev, Event::Kind::Unknown,
                               "no-echo-capability");
            diverged += count_kind(ev, Event::Kind::Diverged);
        }
        CHECK(loud == 1 && diverged == 0);
        CHECK(m.overall() == Chan::Unknown);
        Rig r;
        r.baseline();
        Events ev = r.m.set_capability(true, false, r.t);
        CHECK(count_kind(ev, Event::Kind::Unknown,
                         "capability-removed") == 1);
        CHECK(!r.m.enabled());
    }

    // Dedupe: resent picture dup, behind stale, stale flag,
    // non-first-slice candidate malformed, pic-gap denominator,
    // whole-picture repeats.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const Sample s = mk(10, 0x5e, hash16(0x5e, p, 1));
        r.m.on_picture(r.pic, r.cap, true, false, false, &s, r.t + 16);
        r.m.on_picture((uint16_t)(r.pic - 1), r.cap - 16667, true, false,
                       false, &s, r.t + 32);
        r.m.on_picture((uint16_t)(r.pic + 1), r.cap + 16667, true, true,
                       false, &s, r.t + 48);
        r.m.on_picture((uint16_t)(r.pic + 1), r.cap + 16667, false, false,
                       false, &s, r.t + 64);
        // Whole-picture repeat: same pic, no candidate, no dup.
        r.m.on_picture(r.pic, r.cap, true, false, false, nullptr, r.t + 80);
        // Gap of 5 pictures, one echo: denominator counts gaps.
        r.pic = (uint16_t)(r.pic + 5);
        r.cap += 5 * 16667;
        r.t += 96;
        r.m.on_picture(r.pic, r.cap, true, false, false, &s, r.t);
        Snapshot snap = r.m.snapshot_and_reset_window();
        CHECK(snap.dup == 1 && snap.stale == 2 && snap.malformed == 1);
        CHECK(snap.pics == 6 && snap.echo == 2);
    }

    // pic_seq and cap32 wrap are forward.
    {
        Rig r;
        r.pic = 65534;
        r.cap = 0xffff0000u;
        const uint8_t p[1] = {0};
        r.m.record_send(10, 0x5e, hash16(0x5e, p, 1), r.t);
        for (int i = 0; i < 4; i++)
            r.feed(mk(10, 0x5e, hash16(0x5e, p, 1)), 16);
        CHECK(r.m.overall() == Chan::Match);
        Snapshot s = r.m.snapshot_and_reset_window();
        CHECK(s.pics == 4 && s.echo == 4 && s.stale == 0);
    }

    // Restart adoption: behind pictures running forward are
    // stale until adopted (16), then a new epoch judges anew.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const Sample s = mk(3, 0x44, hash16(0x44, p, 1));
        int restart = 0;
        uint16_t pic = 10;
        uint32_t cap = 500000;
        for (int i = 0; i < 20; i++) {
            r.t += 16; pic++; cap += 16667;
            Events ev = r.m.on_picture(pic, cap, true, false, false, &s, r.t);
            restart += count_kind(ev, Event::Kind::Unknown, "air-restart");
        }
        CHECK(restart == 1);
        // No settings expectation in the new epoch: HELD, and
        // LF/ByteCap MATCH makes the overall HELD, not UNKNOWN.
        CHECK(r.m.channel(Channel::Settings) == Chan::Held);
        CHECK(r.m.overall() == Chan::Held);
        r.pic = pic; r.cap = cap;
        r.m.record_send(4, 0x44, hash16(0x44, p, 1), r.t);
        r.feed(mk(4, 0x44, hash16(0x44, p, 1)));
        CHECK(r.m.overall() == Chan::Match);
    }

    // Stale echo: UNKNOWN, divergence timer pauses across the
    // silence and resumes - no fault during silence, fault
    // after cumulative judged divergence passes 2 s.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        int faults = 0;
        for (int i = 0; i < 15; i++)  // grace, then ~0.5 s diverged
            faults += count_kind(r.feed(mk(10, 0x5e, h, 0), 100),
                                 Event::Kind::WiringFault);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
        for (int i = 0; i < 20; i++)  // echo silence, pics flow
            faults += count_kind(r.feed_noecho(100),
                                 Event::Kind::WiringFault);
        CHECK(r.m.overall() == Chan::Unknown);
        CHECK(faults == 0);
        r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
        for (int i = 0; i < 16; i++)
            faults += count_kind(r.feed(mk(10, 0x5e, h, 0), 100),
                                 Event::Kind::WiringFault);
        CHECK(faults == 1);
    }

    // Valid=0-after-match timeline: echo present (no absence),
    // settings UNKNOWN, LF/ByteCap still judged MATCH, and
    // valid=0 persisting >2 judged s is loud UNKNOWN
    // echo-invalid-persistent exactly once per episode.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        int absent = 0, invalid_loud = 0, diverged = 0;
        for (int i = 0; i < 30; i++) {
            Events ev = r.feed(mk(10, 0x5e, hash16(0x5e, p, 1), -1, 0, 500,
                                  false, false), 100);
            absent += count_kind(ev, Event::Kind::Unknown, "echo-absent");
            invalid_loud += count_kind(ev, Event::Kind::Unknown,
                                       "echo-invalid-persistent");
            diverged += count_kind(ev, Event::Kind::Diverged);
        }
        CHECK(r.m.channel(Channel::Settings) == Chan::Unknown);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Match);
        CHECK(r.m.overall() == Chan::Unknown);
        CHECK(absent == 0 && invalid_loud == 1 && diverged == 0);
        // Snapshot reports LF/ByteCap/failsafe from the invalid
        // echo, seq/cmd stay na.
        Snapshot s = r.m.snapshot_and_reset_window();
        CHECK(s.lf_echo == -1 && s.lf_fs == 0 && s.bc_echo == 0);
        CHECK(s.seq == -1 && s.cmd == -1);
        // Valid echo returns: episode ends, MATCH recovers.
        r.feed(mk(10, 0x5e, hash16(0x5e, p, 1)), 100);
        CHECK(r.m.overall() == Chan::Match);
    }

    // LF OFF mismatch, no-sends timeline: commanded rung 1
    // matches, then commanded OFF is only noted (OFF sends
    // nothing periodically; no LF send is ever recorded) and
    // the echo rung stays 1 with failsafe set. PENDING for
    // the 250 ms grace from the commanded change, then
    // DIVERGED lf-off-mismatch regardless of send recency or
    // failsafe, and a WIRING FAULT past >2 judged s.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.note_lf_commanded(1, r.t, false);
        r.feed(mk(10, 0x5e, h, 1), 100);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        r.in.lf_cmd = -1;
        r.m.note_lf_commanded(-1, r.t, false);
        r.feed(mk(10, 0x5e, h, 1, 0, 500, true), 100);  // in grace
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Pending);
        Events ev = r.feed(mk(10, 0x5e, h, 1, 0, 500, true), 200);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
        CHECK(count_kind(ev, Event::Kind::Diverged,
                         "lf-off-mismatch") == 1);
        int faults = 0;
        for (int i = 0; i < 30; i++)
            faults += count_kind(
                r.feed(mk(10, 0x5e, h, 1, 0, 500, true), 100),
                Event::Kind::WiringFault);
        CHECK(faults == 1);
        Snapshot s = r.m.snapshot_and_reset_window();
        CHECK(s.lf_fs == 1 && s.lf_echo == 1 && s.lf_cmd == -1);
    }

    // Failsafe HELD-budget timeline: commanded rung 1, sends
    // landing (refresh each 100 ms), echo fresh on rung 0 with
    // failsafe=1. HELD for at most 2 judged s, then DIVERGED
    // lf-failsafe-uplink, fault past >2 judged s of that.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        int diverged = 0, faults = 0;
        for (int i = 0; i < 19; i++) {  // 1.9 s of failsafe HELD
            r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
            Events ev = r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100);
            diverged += count_kind(ev, Event::Kind::Diverged);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
        CHECK(diverged == 0);
        Snapshot s = r.m.snapshot_and_reset_window();
        CHECK(s.lf_fs == 1);
        for (int i = 0; i < 10 && diverged == 0; i++) {
            r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
            Events ev = r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100);
            diverged += count_kind(ev, Event::Kind::Diverged,
                                   "lf-failsafe-uplink");
        }
        CHECK(diverged == 1);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
        for (int i = 0; i < 30; i++) {
            r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
            faults += count_kind(
                r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100),
                Event::Kind::WiringFault);
        }
        CHECK(faults == 1);
    }

    // Failsafe no-sends timeline: commanded rung 1 noted but
    // never sent (link down), echo rung 0 failsafe=1 for 4 s:
    // stays HELD, never DIVERGED, never faults.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.note_lf_commanded(1, r.t, false);
        int diverged = 0, faults = 0;
        for (int i = 0; i < 40; i++) {
            Events ev = r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100);
            diverged += count_kind(ev, Event::Kind::Diverged);
            faults += count_kind(ev, Event::Kind::WiringFault);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
        CHECK(diverged == 0 && faults == 0);
    }

    // Failsafe sustained-match reset timeline: 1.5 s of
    // failsafe HELD, then 5+ judged s of sustained MATCH
    // clears the budget, so a new commanded rung mismatching
    // under failsafe is HELD afresh for its own budget.
    // (Brief match does NOT reset - flap probes below.)
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        for (int i = 0; i < 15; i++) {
            r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
            r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
        for (int i = 0; i < 51; i++)  // 5.1 judged s MATCH
            r.feed(mk(10, 0x5e, h, 1, 0, 500, true), 100);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        r.in.lf_cmd = 2;
        r.m.record_lf_send(22, 2, hash16(0x4c, two, 1), r.t);
        for (int i = 0; i < 15; i++) {
            r.m.record_lf_send(23, 2, hash16(0x4c, two, 1), r.t);
            r.feed(mk(10, 0x5e, h, 1, 0, 500, true), 100);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
    }

    // Valid=0 / no-settings timeline: nothing sent this link,
    // echo valid=0 with LF/ByteCap matching - settings HELD
    // (no expectation), overall HELD not permanent UNKNOWN,
    // no invalid-persistent loudness without an expectation.
    // LF then mismatches under valid=0 and still diverges.
    {
        Rig r;
        int invalid_loud = 0;
        for (int i = 0; i < 30; i++) {
            Events ev = r.feed(mk(0, 0, 0, -1, 0, 500, false, false),
                               100);
            invalid_loud += count_kind(ev, Event::Kind::Unknown,
                                       "echo-invalid-persistent");
        }
        CHECK(r.m.channel(Channel::Settings) == Chan::Held);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Match);
        CHECK(r.m.overall() == Chan::Held);
        CHECK(invalid_loud == 0);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        int diverged = 0;
        for (int i = 0; i < 15; i++) {
            r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
            Events ev = r.feed(mk(0, 0, 0, 0, 0, 500, false, false),
                               100);
            diverged += count_kind(ev, Event::Kind::Diverged,
                                   "lf-rung-mismatch");
        }
        CHECK(diverged == 1);
        CHECK(r.m.channel(Channel::Settings) == Chan::Held);
        CHECK(r.m.overall() == Chan::Diverged);
    }

    // Settings-sent valid=0 timeline: PENDING inside the ACK
    // budget, loud echo-invalid-persistent once past 2 judged
    // s, DIVERGED settings-not-applied past the ACK budget -
    // LF/ByteCap MATCH throughout, never masking it.
    {
        Rig r;
        const uint8_t p[1] = {1};
        r.m.record_send(10, 0x44, hash16(0x44, p, 1), r.t);
        int invalid_loud = 0, diverged = 0;
        for (int i = 0; i < 10; i++) {  // 1 s: PENDING
            Events ev = r.feed(mk(0, 0, 0, -1, 0, 500, false, false),
                               100);
            invalid_loud += count_kind(ev, Event::Kind::Unknown,
                                       "echo-invalid-persistent");
            diverged += count_kind(ev, Event::Kind::Diverged);
        }
        CHECK(r.m.channel(Channel::Settings) == Chan::Pending);
        for (int i = 0; i < 30; i++) {
            Events ev = r.feed(mk(0, 0, 0, -1, 0, 500, false, false),
                               100);
            invalid_loud += count_kind(ev, Event::Kind::Unknown,
                                       "echo-invalid-persistent");
            diverged += count_kind(ev, Event::Kind::Diverged,
                                   "settings-not-applied");
        }
        CHECK(invalid_loud == 1 && diverged == 1);
        CHECK(r.m.channel(Channel::Settings) == Chan::Diverged);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        CHECK(r.m.overall() == Chan::Diverged);
    }

    // Fresh-seq retry timeline (air fix): same cmd+hash resent
    // under a new seq, echo advances to the new seq (air
    // publishes on suppression) - MATCH, no divergence, no
    // fault, whether the first send had echoed or not.
    {
        Rig r;
        r.baseline();  // seq 10 cmd 0x5e echoed
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.m.record_send(11, 0x5e, h, r.t);  // retry, fresh seq
        int diverged = 0, faults = 0;
        for (int i = 0; i < 40; i++) {
            Events ev = r.feed(mk(11, 0x5e, h), 100);
            diverged += count_kind(ev, Event::Kind::Diverged);
            faults += count_kind(ev, Event::Kind::WiringFault);
        }
        CHECK(r.m.channel(Channel::Settings) == Chan::Match);
        CHECK(r.m.overall() == Chan::Match);
        CHECK(diverged == 0 && faults == 0);
    }
    {
        Rig r;
        const uint8_t p[1] = {1};
        const uint16_t h = hash16(0x44, p, 1);
        r.m.record_send(10, 0x44, h, r.t);
        r.m.record_send(11, 0x44, h, r.t);  // retry before echo
        Events ev = r.feed(mk(11, 0x44, h), 100);
        CHECK(r.m.channel(Channel::Settings) == Chan::Match);
        CHECK(count_kind(ev, Event::Kind::Diverged) == 0);
    }

    // Stale-seq retry timeline (pre-fix air): same cmd+hash
    // resent under a new seq but the echo stays on the old
    // seq. Documented behaviour: PENDING, then DIVERGED
    // settings-not-applied past the ACK budget - no hash-only
    // match, which could false-MATCH an evicted record.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.m.record_send(11, 0x5e, h, r.t);
        r.feed(mk(10, 0x5e, h), 100);
        CHECK(r.m.channel(Channel::Settings) == Chan::Pending);
        int diverged = 0;
        for (int i = 0; i < 40; i++)
            diverged += count_kind(r.feed(mk(10, 0x5e, h), 100),
                                   Event::Kind::Diverged,
                                   "settings-not-applied");
        CHECK(diverged == 1);
        CHECK(r.m.channel(Channel::Settings) == Chan::Diverged);
    }

    // P1 link-start LF-OFF timeline: OFF send at link start
    // starts the 250 ms grace even though OFF equals the
    // init value; leftover rung on the first fresh echo is
    // PENDING inside grace, DIVERGED past it, fault past
    // >2 judged s. No zero-grace instant divergence.
    {
        Rig r;
        const uint8_t p[1] = {0};
        r.m.record_lf_send(20, -1, hash16(0x4c, p, 1), r.t);
        Events ev = r.feed(mk(0, 0, 0, 1), 100);  // leftover rung
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Pending);
        CHECK(count_kind(ev, Event::Kind::Diverged) == 0);
        ev = r.feed(mk(0, 0, 0, 1), 200);  // past 250 ms grace
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
        CHECK(count_kind(ev, Event::Kind::Diverged,
                         "lf-off-mismatch") == 1);
        int faults = 0;
        for (int i = 0; i < 30; i++)
            faults += count_kind(r.feed(mk(0, 0, 0, 1), 100),
                                 Event::Kind::WiringFault);
        CHECK(faults == 1);
    }
    // P1 first-note variant: no OFF send at all (mode OFF
    // from boot parks none); the first linked tick-note of
    // OFF stamps the grace clock the same way.
    {
        Rig r;  // constructor tick notes lf_cmd=-1 while linked
        r.feed(mk(0, 0, 0, 2), 100);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Pending);
        r.feed(mk(0, 0, 0, 2), 200);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
    }

    // P1b link-start BC-OFF timeline: profile 0 send at link
    // start starts the grace even though 0 equals init;
    // leftover profile PENDING inside grace, DIVERGED past
    // it, fault past >2 judged s.
    {
        Rig r;
        r.m.note_bc_commanded(0, r.t, true);  // OFF send lands
        Events ev = r.feed(mk(0, 0, 0, -1, 2), 900);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        CHECK(count_kind(ev, Event::Kind::Diverged) == 0);
        ev = r.feed(mk(0, 0, 0, -1, 2), 200);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Diverged);
        CHECK(count_kind(ev, Event::Kind::Diverged,
                         "bytecap-profile-mismatch") == 1);
        int faults = 0;
        for (int i = 0; i < 30; i++)
            faults += count_kind(r.feed(mk(0, 0, 0, -1, 2), 100),
                                 Event::Kind::WiringFault);
        CHECK(faults == 1);
    }
    // P1b tick-note variant: BC=0 noted at link start but
    // its send is still queued - leftover profile is
    // PENDING awaiting-send (no divergence clock), loud
    // UNKNOWN bc-not-sent past 3 s, never DIVERGED; the
    // late send then starts grace from the send.
    {
        Rig r;  // constructor tick notes bc_cmd=0 while linked
        int not_sent = 0, diverged = 0;
        Events ev = r.feed(mk(0, 0, 0, -1, 2), 100);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        ev = r.feed(mk(0, 0, 0, -1, 2), 2000);  // still unsent
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        diverged += count_kind(ev, Event::Kind::Diverged);
        ev = r.feed(mk(0, 0, 0, -1, 2), 1100);  // >3 s unsent
        not_sent += count_kind(ev, Event::Kind::Unknown,
                               "bc-not-sent");
        diverged += count_kind(ev, Event::Kind::Diverged);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Unknown);
        CHECK(not_sent == 1 && diverged == 0);
        r.m.note_bc_commanded(0, r.t, true);  // send finally lands
        r.feed(mk(0, 0, 0, -1, 2), 900);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        r.feed(mk(0, 0, 0, -1, 2), 200);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Diverged);
    }

    // P2 combined link-start leftover timeline: LF OFF and
    // ByteCap 0 both sent at link start, first fresh echo
    // carries a leftover rung AND profile - both PENDING,
    // LF diverges after its 250 ms grace, ByteCap after
    // its 1000 ms grace, neither instantly.
    {
        Rig r;
        const uint8_t p[1] = {0};
        r.m.record_lf_send(20, -1, hash16(0x4c, p, 1), r.t);
        r.m.note_bc_commanded(0, r.t, true);
        Events ev = r.feed(mk(0, 0, 0, 1, 2), 100);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Pending);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        CHECK(count_kind(ev, Event::Kind::Diverged) == 0);
        r.feed(mk(0, 0, 0, 1, 2), 200);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Diverged);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        r.feed(mk(0, 0, 0, 1, 2), 800);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Diverged);
    }

    // No-capability variants timeline: lf_cap/bc_cap false
    // is HELD in both directions (commanded OFF / profile 0
    // with leftover echo, and commanded rung/profile with
    // off echo), never DIVERGED, never faults; a matching
    // echo is still MATCH.
    {
        Rig r;
        r.in.lf_cap = false;
        r.in.bc_cap = false;
        r.m.tick(r.in, r.t);  // caps land before judging
        int diverged = 0, faults = 0;
        for (int i = 0; i < 40; i++) {
            Events ev = r.feed(mk(0, 0, 0, 1, 2), 100);
            diverged += count_kind(ev, Event::Kind::Diverged);
            faults += count_kind(ev, Event::Kind::WiringFault);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Held);
        r.in.lf_cmd = 1;
        r.in.bc_cmd = 2;
        r.m.note_lf_commanded(1, r.t, false);
        r.m.note_bc_commanded(2, r.t);
        for (int i = 0; i < 40; i++) {
            Events ev = r.feed(mk(0, 0, 0, -1, 0), 100);
            diverged += count_kind(ev, Event::Kind::Diverged);
            faults += count_kind(ev, Event::Kind::WiringFault);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Held);
        CHECK(diverged == 0 && faults == 0);
        r.feed(mk(0, 0, 0, 1, 2), 100);  // echo matches command
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Match);
    }

    // Failsafe HELD flap timeline (match-clear probe):
    // 1.9 s HELD + 0.1 s match, x6. The brief match resets
    // neither budget nor divergence timer, so the budget
    // accumulates across episodes and the fault lands.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        int faults = 0, diverged = 0;
        for (int cycle = 0; cycle < 6; cycle++) {
            for (int i = 0; i < 19; i++) {
                r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
                Events ev = r.feed(mk(10, 0x5e, h, 0, 0, 500, true),
                                   100);
                faults += count_kind(ev, Event::Kind::WiringFault);
                diverged += count_kind(ev, Event::Kind::Diverged,
                                       "lf-failsafe-uplink");
            }
            if (cycle == 0)
                CHECK(r.m.channel(Channel::LinkFallback) ==
                      Chan::Held);
            Events ev = r.feed(mk(10, 0x5e, h, 1, 0, 500, true),
                               100);  // 0.1 s match-clear
            faults += count_kind(ev, Event::Kind::WiringFault);
            CHECK(r.m.channel(Channel::LinkFallback) == Chan::Match);
        }
        CHECK(diverged >= 1);
        CHECK(faults == 1);
    }
    // Failsafe HELD flap timeline (failsafe-clear probe):
    // 1.9 s HELD + 0.1 s failsafe-clear mismatch, x6 - same
    // accumulation, fault lands; brief clear resets nothing.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        int faults = 0;
        for (int cycle = 0; cycle < 6; cycle++) {
            for (int i = 0; i < 19; i++) {
                r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
                faults += count_kind(
                    r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100),
                    Event::Kind::WiringFault);
            }
            faults += count_kind(
                r.feed(mk(10, 0x5e, h, 0, 0, 500, false), 100),
                Event::Kind::WiringFault);  // 0.1 s clear
        }
        CHECK(faults == 1);
    }

    // Failsafe pause-by-stopping-sends timeline: budget
    // pauses (never resets) when sends stop - HELD again
    // once the last send ages out, no fault during the
    // pause - and resuming sends diverges at once on the
    // preserved budget, faulting on the preserved timer.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.lf_cmd = 1;
        r.m.record_lf_send(20, 1, hash16(0x4c, one, 1), r.t);
        for (int i = 0; i < 15; i++) {  // 1.5 s HELD, sends land
            r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
            r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100);
        }
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
        int faults = 0;
        for (int i = 0; i < 40; i++)  // sends stopped, 4 s
            faults += count_kind(
                r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100),
                Event::Kind::WiringFault);
        CHECK(r.m.channel(Channel::LinkFallback) == Chan::Held);
        CHECK(faults == 0);
        for (int i = 0; i < 30 && faults == 0; i++) {
            r.m.record_lf_send(21, 1, hash16(0x4c, one, 1), r.t);
            faults += count_kind(
                r.feed(mk(10, 0x5e, h, 0, 0, 500, true), 100),
                Event::Kind::WiringFault);
            if (i == 0)
                CHECK(r.m.channel(Channel::LinkFallback) ==
                      Chan::Diverged);
        }
        CHECK(faults == 1);
    }

    // P3 ByteCap not-sent timeline: profile tick-noted,
    // command never sent while pictures flow - PENDING
    // awaiting-send, loud UNKNOWN bc-not-sent once past
    // 3 s, never DIVERGED, never faults.
    {
        Rig r;
        r.baseline();
        const uint8_t p[1] = {0};
        const uint16_t h = hash16(0x5e, p, 1);
        r.in.bc_cmd = 2;  // tick notes it on the next feed
        int not_sent = 0, diverged = 0, faults = 0;
        for (int i = 0; i < 29; i++) {
            Events ev = r.feed(mk(10, 0x5e, h, -1, 0), 100);
            not_sent += count_kind(ev, Event::Kind::Unknown,
                                   "bc-not-sent");
            diverged += count_kind(ev, Event::Kind::Diverged);
        }
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Pending);
        for (int i = 0; i < 20; i++) {
            Events ev = r.feed(mk(10, 0x5e, h, -1, 0), 100);
            not_sent += count_kind(ev, Event::Kind::Unknown,
                                   "bc-not-sent");
            diverged += count_kind(ev, Event::Kind::Diverged);
            faults += count_kind(ev, Event::Kind::WiringFault);
        }
        CHECK(r.m.channel(Channel::ByteCap) == Chan::Unknown);
        CHECK(not_sent == 1 && diverged == 0 && faults == 0);
    }

    if (fails) std::printf("%d echo_shadow checks FAILED\n", fails);
    else std::printf("echo_shadow checks passed\n");
    return fails ? 1 : 0;
}
