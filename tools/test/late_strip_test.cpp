// Late strips (radio/late_strip.hpp): classification against the
// newest picture, and StripVideo's per-packet picture number over
// the reorder interleave N s0 s1, N+1 s0, N s2 s3, N+1 s1 s2 s3.
#include "radio/late_strip.hpp"

#include <cstdio>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

using namespace late_strip;

int main() {
    // Classification.
    CHECK(classify(0, true, 2, false) == Kind::Same);
    CHECK(classify(1, true, 0, false) == Kind::Forward);
    CHECK(classify(5, true, 0, false) == Kind::Forward);   // gap: frames lost
    CHECK(classify(-1, true, 2, true) == Kind::Late);
    CHECK(classify(-1, true, 3, true) == Kind::Late);
    CHECK(classify(-1, true, 1, true) == Kind::Late);
    CHECK(classify(-1, true, 0, true) == Kind::Behind);    // strip 0 behind: stale path
    CHECK(classify(-1, false, 2, true) == Kind::Behind);   // whole picture
    CHECK(classify(-1, true, -1, true) == Kind::Behind);   // idx not said
    CHECK(classify(-1, true, 2, false) == Kind::Behind);   // newer capture: restart case
    CHECK(classify(-2, true, 3, true) == Kind::Behind);    // two behind: stale path
    CHECK(delta_of(0, 65535) == 1);
    CHECK(delta_of(65535, 0) == -1);

    // The reorder interleave, packet picture numbers and anchor.
    {
        int64_t anchor = 100;   // picture N unwrapped
        struct P { uint16_t hseq; int idx; int64_t pic; bool adv; };
        // N=100, N+1=101: s0 s1, N+1 s0, N s2 s3 (late), N+1 s1 s2 s3
        const P seq[] = {
            {100, 0, 100, false}, {100, 1, 100, false},
            {101, 0, 101, true},
            {100, 2, 100, false}, {100, 3, 100, false},
            {101, 1, 101, false}, {101, 2, 101, false}, {101, 3, 101, false},
        };
        for (const P& p : seq) {
            CHECK(packet_pic(anchor, p.hseq) == p.pic);
            CHECK(advances_anchor(anchor, p.hseq) == p.adv);
            if (p.adv) anchor = p.pic;
            // Classification against the newest (anchor after s0 of
            // N+1): late strips are exactly N s2/s3.
            const int d = delta_of(p.hseq, (uint16_t)anchor);
            const bool late = classify(d, true, p.idx, p.pic < anchor) == Kind::Late;
            CHECK(late == (p.hseq == 100 && p.idx >= 2));
        }
        CHECK(anchor == 101);
    }
    // Wrap interleave: N=65535, N+1=0.
    {
        int64_t anchor = 65535;
        CHECK(packet_pic(anchor, 0) == 65536);
        CHECK(advances_anchor(anchor, 0));
        anchor = 65536;
        CHECK(packet_pic(anchor, 65535) == 65535);
        CHECK(!advances_anchor(anchor, 65535));
        CHECK(classify(delta_of(65535, 0), true, 3, true) == Kind::Late);
    }

    // Anchor re-base on counter restart (run 70): the g19b9f6af
    // flight - anchor high, air seq restarted below it, every
    // picture behind forever and cap_air_us 0 all flight.
    {
        Anchor a; bool rb = false;
        CHECK(a.packet(13380, 0, rb) == 13380 && !rb);
        CHECK(a.packet(13381, 0, rb) == 13381 && !rb);
        // Restart far behind: immediate re-base on strip 0.
        CHECK(a.packet(0, 0, rb) == 0 && rb);
        CHECK(a.pic == 0);
        CHECK(a.packet(1, 0, rb) == 1 && !rb);
        CHECK(a.packet(1, 3, rb) == 1 && !rb);   // same picture
        CHECK(a.packet(2, 0, rb) == 2 && !rb);
        CHECK(a.packet(1, 3, rb) == 1 && !rb);   // late strip, no drag
        CHECK(a.pic == 2);
    }
    {
        // Small regression: three advancing strip 0s behind.
        Anchor a; bool rb = false;
        a.packet(100, 0, rb);
        CHECK(a.packet(90, 0, rb) == 90 && !rb);
        CHECK(a.packet(91, 0, rb) == 91 && !rb);
        CHECK(a.packet(92, 0, rb) == 92 && rb);
        CHECK(a.packet(93, 0, rb) == 93 && !rb);
    }
    {
        // One out-of-order strip 0 never re-bases; forward resets.
        Anchor a; bool rb = false;
        a.packet(100, 0, rb);
        a.packet(101, 0, rb);
        CHECK(a.packet(100, 0, rb) == 100 && !rb);
        CHECK(a.packet(102, 0, rb) == 102 && !rb);
        CHECK(a.packet(101, 0, rb) == 101 && !rb);
        CHECK(a.packet(103, 0, rb) == 103 && !rb);
        CHECK(a.pic == 103);
        // Late strips behind do not build a streak.
        CHECK(a.packet(102, 3, rb) == 102 && !rb);
        CHECK(a.packet(102, 2, rb) == 102 && !rb);
        CHECK(a.pic == 103);
    }

    printf("%d checks, %d failed\n", checks, failures);
    return failures != 0;
}
