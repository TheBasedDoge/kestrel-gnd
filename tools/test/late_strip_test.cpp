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

    printf("%d checks, %d failed\n", checks, failures);
    return failures != 0;
}
