// Air log stream (base/air_log.hpp, run110): KA_MSG_LOG parse +
// sanitize, FE A5 frame reassembly across control reads, chunk
// reassembly by run_id + offset into sidecar markers, the
// logstream capability / commanded-vs-running gate, and the
// sidecar writer's card discipline. Regression timelines named
// for the bugs they pin: split frame across reads, flap
// mid-catch-up, air reboot same offset new run, card full
// mid-stream, Debug toggle spam.
#include "base/air_log.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_HAS(hay, needle) do { checks++; \
    if ((hay).find(needle) == std::string::npos) { failures++; \
        printf("FAIL %s:%d: missing [%s] in [%s]\n", __FILE__, __LINE__, \
               needle, (hay).c_str()); } } while (0)

using namespace air_log;

static Chunk mk(uint32_t run, uint64_t offset, const std::string& text,
                uint8_t flags = 0, uint32_t dropped = 0) {
    Chunk c;
    c.flags = flags;
    c.run_id = run;
    c.offset = offset;
    c.dropped_before = dropped;
    c.text = text;
    return c;
}

// A KA_MSG_LOG payload (cmd byte included), as on the wire.
static std::vector<uint8_t> payload(uint8_t flags, uint32_t run,
                                    uint64_t offset, uint32_t dropped,
                                    const std::string& text) {
    std::vector<uint8_t> pl(kChunkHeader);
    pl[0] = kMsgLog;
    pl[1] = kWireVersion;
    pl[2] = flags;
    pl[3] = 0;
    for (int i = 0; i < 4; i++) pl[4 + i] = (run >> (8 * i)) & 0xFF;
    for (int i = 0; i < 8; i++) pl[8 + i] = (offset >> (8 * i)) & 0xFF;
    for (int i = 0; i < 4; i++) pl[16 + i] = (dropped >> (8 * i)) & 0xFF;
    pl.insert(pl.end(), text.begin(), text.end());
    return pl;
}

// An FE A5 sky frame around a payload (cmd byte included).
static std::vector<uint8_t> frame(const std::vector<uint8_t>& pl,
                                  uint8_t seq = 7, bool ack = false) {
    const unsigned len16 = ((unsigned)pl.size() << 4) | (ack ? 8 : 0);
    std::vector<uint8_t> f = {0xFE, 0xA5, 0, seq,
                              (uint8_t)(len16 & 0xFF),
                              (uint8_t)(len16 >> 8)};
    f[2] = (uint8_t)(f[3] + f[4] + f[5]);
    f.insert(f.end(), pl.begin(), pl.end());
    f.push_back(0);  // pad
    const uint32_t crc = crc32c(f.data(), f.size());
    for (int i = 0; i < 4; i++) f.push_back((crc >> (8 * i)) & 0xFF);
    return f;
}

static std::string read_file(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

int main() {
    // ---- parse + sanitize + hostile lengths ----
    {
        Chunk c;
        const auto pl = payload(kFlagResyncStart, 0xdeadbeef, 123456789012ull,
                                42, "hello\n");
        CHECK(parse_chunk(pl.data(), pl.size(), &c));
        CHECK(c.flags == kFlagResyncStart && c.run_id == 0xdeadbeef);
        CHECK(c.offset == 123456789012ull && c.dropped_before == 42);
        CHECK(c.text == "hello\n");
        // Zero-text resync is a valid chunk (running proof).
        const auto z = payload(kFlagResyncStart, 1, 0, 0, "");
        CHECK(parse_chunk(z.data(), z.size(), &c) && c.text.empty());
        // Hostile: wrong cmd, wrong version, short, oversized.
        auto bad = pl; bad[0] = 0x50;
        CHECK(!parse_chunk(bad.data(), bad.size(), &c));
        bad = pl; bad[1] = 2;
        CHECK(!parse_chunk(bad.data(), bad.size(), &c));
        CHECK(!parse_chunk(pl.data(), kChunkHeader - 1, &c));
        const auto big = payload(0, 1, 0, 0, std::string(kMaxText + 1, 'x'));
        CHECK(!parse_chunk(big.data(), big.size(), &c));
        const auto max = payload(0, 1, 0, 0, std::string(kMaxText, 'x'));
        CHECK(parse_chunk(max.data(), max.size(), &c));
        CHECK(!parse_chunk(nullptr, 0, &c));
        // Sanitize: controls, DEL, high bytes, CR, tab become '?'.
        const uint8_t raw[] = {'a', 0x00, 0x1b, '[', '3', '1', 'm', '\r',
                               '\t', 0x7f, 0x80, 0xff, '\n', '~', ' '};
        CHECK(sanitize(raw, sizeof raw) == "a??[31m?????\n~ ");
    }

    // ---- markers, exact ----
    CHECK(start_marker(100, 0xab, 5, true) ==
          "=== air-log start ground_ms=100 run=000000ab offset=5 "
          "resync=1 ===\n");
    CHECK(start_marker(100, 0xab, 5, false) ==
          "=== air-log start ground_ms=100 run=000000ab offset=5 "
          "resync=0 ===\n");
    CHECK(gap_marker(100, 0xab, 5, 9, 4) ==
          "=== air-log gap ground_ms=100 run=000000ab expected=5 got=9 "
          "dropped=4 ===\n");
    CHECK(receipt_marker(100, 0xab, 5) ==
          "=== air-log receipt ground_ms=100 run=000000ab offset=5 ===\n");
    CHECK(end_marker(100, "debug_off", 12, 1) ==
          "=== air-log end ground_ms=100 reason=debug_off bytes=12 "
          "gaps=1 ===\n");
    CHECK(sidecar_path("/mnt/sd/fpvOS_20261216_120000.log") ==
          "/mnt/sd/fpvOS_20261216_120000.log.air.log");
    CHECK(sidecar_path("").empty());

    // ---- frame scanner: split frame across reads (regression) ----
    {
        FrameScanner sc;
        std::vector<Chunk> out;
        const auto f = frame(payload(kFlagResyncStart, 9, 0, 0, "split me\n"));
        // Every split point: nothing until complete, then one chunk.
        for (size_t cut = 1; cut < f.size(); cut++) {
            FrameScanner s2;
            std::vector<Chunk> o2;
            s2.feed(f.data(), cut, &o2);
            CHECK(o2.empty());
            s2.feed(f.data() + cut, f.size() - cut, &o2);
            CHECK(o2.size() == 1 && o2[0].text == "split me\n");
        }
        // Byte at a time, with garbage and a telemetry frame mixed in.
        const auto telem = frame({0x05, 1, 2, 3, 4});
        std::vector<uint8_t> stream = {0x00, 0xFE, 0x11, 0xFE};
        stream.insert(stream.end(), telem.begin(), telem.end());
        stream.insert(stream.end(), f.begin(), f.end());
        for (uint8_t b : stream) sc.feed(&b, 1, &out);
        CHECK(out.size() == 1 && out[0].run_id == 9);
        CHECK(sc.stats().frames == 2 && sc.stats().log_frames == 1);
        // Batched: three log frames in one read.
        std::vector<uint8_t> batch;
        for (int i = 0; i < 3; i++) {
            const auto g = frame(payload(0, 9, (uint64_t)i * 2, 0, "x\n"),
                                 (uint8_t)(10 + i));
            batch.insert(batch.end(), g.begin(), g.end());
        }
        out.clear();
        sc.feed(batch.data(), batch.size(), &out);
        CHECK(out.size() == 3);
        // Bad CRC: refused, and a real frame after it still lands.
        auto corrupt = frame(payload(0, 9, 100, 0, "bad\n"));
        corrupt[25] ^= 0xFF;
        const auto good = frame(payload(0, 9, 100, 0, "good\n"));
        std::vector<uint8_t> both = corrupt;
        both.insert(both.end(), good.begin(), good.end());
        out.clear();
        sc.feed(both.data(), both.size(), &out);
        CHECK(out.size() == 1 && out[0].text == "good\n");
        CHECK(sc.stats().bad_crc >= 1);
        // A false sync with a plausible header cannot swallow the
        // real frame inside its claimed body.
        std::vector<uint8_t> fake = {0xFE, 0xA5, 0, 1, 0, 0};
        const unsigned flen = (unsigned)(good.size() + 20) << 4;
        fake[4] = flen & 0xFF; fake[5] = flen >> 8;
        fake[2] = (uint8_t)(fake[3] + fake[4] + fake[5]);
        fake.insert(fake.end(), good.begin(), good.end());
        fake.insert(fake.end(), 40, 0x55);  // complete the claimed body
        out.clear();
        sc.feed(fake.data(), fake.size(), &out);
        CHECK(out.size() == 1 && out[0].text == "good\n");
        // Bounded carry: endless partial frame garbage.
        FrameScanner s3;
        std::vector<Chunk> o3;
        const std::vector<uint8_t> junk(60000, 0xFE);
        s3.feed(junk.data(), junk.size(), &o3);
        CHECK(o3.empty() && s3.carry() <= FrameScanner::kMaxCarry);
        // Oversized body claim is resynced past, not waited on.
        std::vector<uint8_t> huge = {0xFE, 0xA5, 0, 1, 0xF0, 0xFF};
        huge[2] = (uint8_t)(huge[3] + huge[4] + huge[5]);
        huge.insert(huge.end(), good.begin(), good.end());
        out.clear();
        sc.feed(huge.data(), huge.size(), &out);
        CHECK(out.size() == 1 && out[0].text == "good\n");
    }

    // ---- reassembler: order, dup, overlap ----
    {
        Reassembler r;
        std::string out = r.feed(mk(1, 0, "one\n", kFlagResyncStart), 1000);
        CHECK_HAS(out, "=== air-log start ground_ms=1000 run=00000001 "
                       "offset=0 resync=1 ===\n");
        CHECK_HAS(out, "=== air-log receipt ground_ms=1000 run=00000001 "
                       "offset=0 ===\n");
        CHECK_HAS(out, "one\n");
        out = r.feed(mk(1, 4, "two\n"), 1100);
        CHECK(out == "two\n");
        // Exact duplicate and overlap trim.
        out = r.feed(mk(1, 4, "two\n"), 1200);
        CHECK(out.empty() && r.stats().dupe_bytes == 4);
        out = r.feed(mk(1, 6, "o\nthree\n"), 1300);  // "o\n" already had
        CHECK(out == "three\n" && r.stats().dupe_bytes == 6);
        CHECK(r.expected() == 14 && r.stats().bytes == 14);
        // Resync catch-up behind expected trims, receipt lands.
        out = r.feed(mk(1, 0, "one\ntwo\nthree\n", kFlagCatchup |
                        kFlagResyncStart), 1400);
        CHECK_HAS(out, "receipt ground_ms=1400");
        CHECK(r.stats().bytes == 14);
    }

    // ---- out-of-order hold, drain, gap timeout ----
    {
        Reassembler r;
        // A plain first chunk (no resync_start) marks resync=0:
        // the grader reads a dropped head off this, not offset.
        CHECK_HAS(r.feed(mk(2, 0, "a\n"), 0),
                  "start ground_ms=0 run=00000002 offset=0 resync=0");
        std::string out = r.feed(mk(2, 6, "d\n"), 100);  // c missing
        CHECK(out.empty() && r.held_chunks() == 1);
        out = r.feed(mk(2, 2, "b\n"), 200);
        CHECK(out == "b\n");  // d still held behind missing c
        out = r.feed(mk(2, 4, "c\n"), 300);
        CHECK(out == "c\nd\n" && r.held_chunks() == 0);
        // Gap timeout: held chunk flushes behind a gap marker.
        r.feed(mk(2, 12, "f\n"), 1000);  // 8..11 missing
        CHECK(r.tick(2999).empty());
        out = r.tick(3000);
        CHECK_HAS(out, "gap ground_ms=3000 run=00000002 expected=8 "
                       "got=12 dropped=4");
        CHECK_HAS(out, "receipt ground_ms=3000");
        CHECK_HAS(out, "f\n");
        CHECK(r.stats().gaps == 1 && r.stats().gap_bytes == 4);
        // The missing chunk arriving late is a duplicate now.
        out = r.feed(mk(2, 8, "e\ne\n"), 3100);
        CHECK(out.empty());
    }

    // ---- gap flag and resync ahead mark immediately ----
    {
        Reassembler r;
        r.feed(mk(3, 0, "a\n"), 0);
        std::string out = r.feed(mk(3, 10, "b\n", kFlagGap, 8), 100);
        CHECK_HAS(out, "expected=2 got=10 dropped=8");
        CHECK_HAS(out, "b\n");
        out = r.feed(mk(3, 100, "c\n", kFlagResyncStart), 200);
        CHECK_HAS(out, "expected=12 got=100 dropped=88");
        CHECK_HAS(out, "receipt");
        // Absurd offset ahead without resync is refused, stream lives.
        out = r.feed(mk(3, 1ull << 40, "x\n"), 300);
        CHECK(out.empty() && r.stats().rejected == 1);
        out = r.feed(mk(3, 102, "d\n"), 400);
        CHECK(out == "d\n");
        // Wrap-hostile offset, even with resync, is refused.
        out = r.feed(mk(3, ~0ull - 1, "x\n", kFlagResyncStart), 500);
        CHECK(out.empty() && r.stats().rejected == 2);
        out = r.feed(mk(3, 104, "e\n"), 600);
        CHECK(out == "e\n");
    }

    // ---- new run: air reboot same offset, new run (regression) ----
    {
        Reassembler r;
        r.feed(mk(10, 0, "old boot\n"), 0);
        r.feed(mk(10, 20, "held\n"), 100);  // held behind a gap
        std::string out = r.feed(mk(11, 0, "new boot\n", kFlagResyncStart),
                                 200);
        // Old held evidence flushes behind its gap first.
        CHECK_HAS(out, "run=0000000a expected=9 got=20");
        CHECK_HAS(out, "held\n");
        CHECK_HAS(out, "start ground_ms=200 run=0000000b offset=0 resync=1");
        CHECK_HAS(out, "new boot\n");
        CHECK(r.run_id() == 11 && r.expected() == 9);
        // Rotation resetting the offset under one run: new segment.
        out = r.feed(mk(11, 0, "rotated\n", kFlagRotation), 300);
        CHECK_HAS(out, "start ground_ms=300 run=0000000b offset=0 resync=0");
        CHECK_HAS(out, "rotated\n");
        // End flag closes the segment behind an end marker.
        out = r.feed(mk(11, 8, "bye\n", kFlagEnd), 400);
        CHECK_HAS(out, "bye\n");
        CHECK_HAS(out, "end ground_ms=400 reason=air_end");
        CHECK(!r.segment_open());
    }

    // ---- held bounds: count and bytes flush, never grow ----
    {
        Reassembler r;
        r.feed(mk(4, 0, "a\n"), 0);
        for (int i = 0; i < 300; i++)
            r.feed(mk(4, 1000 + (uint64_t)i * 2, "x\n"), 100 + i);
        CHECK(r.held_chunks() <= Reassembler::kMaxHeldChunks);
        CHECK(r.held_bytes() <= Reassembler::kMaxHeldBytes);
        CHECK(r.stats().gaps >= 1);  // full hold flushed with markers
        Reassembler r2;
        r2.feed(mk(4, 0, "a\n"), 0);
        const std::string big(kMaxText, 'y');
        for (int i = 0; i < 200; i++)
            r2.feed(mk(4, 100000 + (uint64_t)i * kMaxText, big), 100);
        CHECK(r2.held_bytes() <= Reassembler::kMaxHeldBytes);
    }

    // ---- verifier timeline: GAP flag at offset == expected
    // (double rotation / copytruncate lost generation) ----
    {
        // The successor generation starts exactly where the old
        // stream ended; offsets look contiguous, dropped=0
        // (unknown). It must gap-mark, never silently concatenate.
        Reassembler r;
        r.feed(mk(20, 0, "old gen\n"), 0);            // expected 8
        std::string out = r.feed(mk(20, 8, "new gen\n", kFlagGap, 0), 100);
        CHECK_HAS(out, "gap ground_ms=100 run=00000014 expected=8 "
                       "got=8 dropped=0");
        CHECK_HAS(out, "new gen\n");
        CHECK(r.stats().gaps == 1 && r.stats().gap_bytes == 0);
        CHECK(r.expected() == 16);
        // dropped_before known: counted in the marker and stats.
        out = r.feed(mk(20, 16, "third\n", kFlagGap, 512), 200);
        CHECK_HAS(out, "expected=16 got=16 dropped=512");
        CHECK(r.stats().gaps == 2 && r.stats().gap_bytes == 512);
        // Gap flag on the very first chunk of a segment: the
        // dropped start is marked too.
        Reassembler r2;
        out = r2.feed(mk(21, 4096, "mid\n", kFlagGap | kFlagResyncStart,
                         4096), 0);
        CHECK_HAS(out, "start ground_ms=0 run=00000015 offset=4096 resync=1");
        CHECK_HAS(out, "expected=4096 got=4096 dropped=4096");
        CHECK(r2.stats().gaps == 1);
    }

    // ---- verifier timeline: END chunk ahead of expected ----
    {
        // Middle missing, then the air ends: gap + text + end,
        // segment closed - not held, not dropped.
        Reassembler r;
        r.feed(mk(22, 0, "head\n"), 0);               // expected 5
        std::string out = r.feed(mk(22, 100, "tail\n", kFlagEnd), 100);
        CHECK_HAS(out, "gap ground_ms=100 run=00000016 expected=5 "
                       "got=100 dropped=95");
        CHECK_HAS(out, "tail\n");
        CHECK_HAS(out, "end ground_ms=100 reason=air_end");
        CHECK(!r.segment_open() && r.stats().gaps == 1);
        // Empty END ahead (disable taken after a loss): gap+end.
        Reassembler r2;
        r2.feed(mk(22, 0, "head\n"), 0);
        out = r2.feed(mk(22, 50, "", kFlagEnd), 100);
        CHECK_HAS(out, "expected=5 got=50 dropped=45");
        CHECK_HAS(out, "reason=air_end");
        CHECK(!r2.segment_open());
        // Held evidence flushes before the end gap, in order.
        Reassembler r3;
        r3.feed(mk(22, 0, "head\n"), 0);
        r3.feed(mk(22, 20, "held\n"), 50);            // held
        out = r3.feed(mk(22, 40, "tail\n", kFlagEnd), 100);
        CHECK(out.find("held\n") < out.find("tail\n"));
        CHECK_HAS(out, "reason=air_end");
        CHECK(!r3.segment_open() && r3.held_chunks() == 0);
    }

    // ---- verifier round2: GAP/END chunk >1 MiB ahead ----
    {
        // A >1 MiB loss confessed by the gap flag gap-marks and
        // the stream continues; refusing it wedged every later
        // chunk against the pre-loss expected, silently.
        const uint64_t jump = 2ull * 1024 * 1024;
        Reassembler r;
        r.feed(mk(26, 0, "head\n", kFlagResyncStart), 0);  // exp 5
        std::string out = r.feed(mk(26, 5 + jump, "after\n", kFlagGap,
                                    (uint32_t)jump), 100);
        CHECK_HAS(out, "gap ground_ms=100 run=0000001a expected=5 "
                       "got=2097157 dropped=2097152");
        CHECK_HAS(out, "after\n");
        CHECK(r.stats().rejected == 0 && r.stats().gaps == 1);
        out = r.feed(mk(26, 5 + jump + 6, "next\n"), 200);
        CHECK(out == "next\n");  // stream continues, not wedged
        // END|GAP the same distance: gap-mark, text, close.
        Reassembler r2;
        r2.feed(mk(26, 0, "head\n", kFlagResyncStart), 0);
        out = r2.feed(mk(26, 5 + jump, "tail\n", kFlagEnd | kFlagGap,
                         (uint32_t)jump), 100);
        CHECK_HAS(out, "expected=5 got=2097157 dropped=2097152");
        CHECK_HAS(out, "tail\n");
        CHECK_HAS(out, "end ground_ms=100 reason=air_end");
        CHECK(!r2.segment_open() && r2.stats().rejected == 0);
        // END alone that far ahead closes behind its gap too.
        Reassembler r3;
        r3.feed(mk(26, 0, "head\n", kFlagResyncStart), 0);
        out = r3.feed(mk(26, 5 + jump, "", kFlagEnd), 100);
        CHECK_HAS(out, "expected=5 got=2097157 dropped=2097152");
        CHECK_HAS(out, "reason=air_end");
        CHECK(!r3.segment_open() && r3.stats().rejected == 0);
        // A plain chunk that far ahead is still refused - and
        // the first refusal is surfaced loud exactly once, the
        // count riding stats thereafter.
        Reassembler r4;
        r4.feed(mk(26, 0, "head\n", kFlagResyncStart), 0);
        out = r4.feed(mk(26, 5 + jump, "far\n"), 100);
        CHECK(out.empty() && r4.stats().rejected == 1);
        Reassembler::Rejected rej;
        CHECK(r4.take_rejected_loud(&rej));
        CHECK(rej.run_id == 26 && rej.offset == 5 + jump &&
              rej.flags == 0 && rej.expected == 5);
        out = r4.feed(mk(26, 5 + jump + 4, "far2\n"), 200);
        CHECK(out.empty() && r4.stats().rejected == 2);
        CHECK(!r4.take_rejected_loud(&rej));  // loud once only
        out = r4.feed(mk(26, 5, "real\n"), 300);
        CHECK(out == "real\n");  // real stream unharmed
        // kMaxOffset stays absolute: even GAP/END past it refuse.
        out = r4.feed(mk(26, (1ull << 40) + jump, "evil\n",
                         kFlagGap | kFlagEnd), 400);
        CHECK(out.empty() && r4.stats().rejected == 3);
        CHECK(r4.segment_open() && r4.expected() == 10);
        // reset() re-arms the loud-once for the next session.
        r4.reset();
        r4.feed(mk(26, 0, "head\n", kFlagResyncStart), 0);
        r4.feed(mk(26, 5 + jump, "far\n"), 100);
        CHECK(r4.take_rejected_loud(&rej));
    }

    // ---- verifier timeline: resync rewind past catch-up bound ----
    {
        // expected far ahead; resync_start rewound by more than
        // 128 KiB is a new segment, not dup-trim forever.
        Reassembler r;
        const uint64_t far = Reassembler::kCatchupBound + 4096;
        r.feed(mk(23, far, "live\n", kFlagResyncStart), 0);
        CHECK(r.expected() == far + 5);
        std::string out = r.feed(mk(23, 0, "rewound\n",
                                    kFlagResyncStart), 100);
        CHECK_HAS(out, "start ground_ms=100 run=00000017 offset=0 resync=1");
        CHECK_HAS(out, "rewound\n");
        CHECK(r.expected() == 8);
        // The rewound stream continues from its own offsets.
        out = r.feed(mk(23, 8, "next\n"), 200);
        CHECK(out == "next\n");
        // Within the bound it is still duplicate catch-up: trim,
        // no new segment. Exactly at the bound too (not >).
        Reassembler r2;
        r2.feed(mk(23, 0, "a\n"), 0);
        r2.feed(mk(23, Reassembler::kCatchupBound, "b\n",
                   kFlagResyncStart), 10);  // gap-marked jump
        const uint64_t exp2 = r2.expected();
        out = r2.feed(mk(23, exp2 - Reassembler::kCatchupBound,
                         "dupe\n", kFlagCatchup | kFlagResyncStart), 20);
        CHECK(out.find("air-log start") == std::string::npos);
        CHECK(r2.expected() == exp2);
        // One byte past the bound: new segment.
        out = r2.feed(mk(23, exp2 - Reassembler::kCatchupBound - 1,
                         "new\n", kFlagResyncStart), 30);
        CHECK_HAS(out, "air-log start");
        CHECK_HAS(out, "new\n");
    }

    // ---- verifier timeline: hostile new run_id offset 2^41 ----
    {
        // Bounds validated BEFORE the segment switch: no markers,
        // no flip, held evidence untouched, real stream resumes.
        Reassembler r;
        r.feed(mk(24, 0, "real\n"), 0);
        r.feed(mk(24, 20, "held\n"), 50);             // held
        std::string out = r.feed(mk(25, 1ull << 41, "evil\n",
                                    kFlagResyncStart), 100);
        CHECK(out.empty());
        CHECK(r.run_id() == 24 && r.expected() == 5);
        CHECK(r.held_chunks() == 1 && r.stats().rejected == 1);
        out = r.feed(mk(24, 5, "more\n"), 200);
        CHECK_HAS(out, "more\n");
        // Hostile first chunk ever: no segment opens.
        Reassembler r2;
        out = r2.feed(mk(25, 1ull << 41, "evil\n"), 0);
        CHECK(out.empty() && !r2.segment_open());
        CHECK(r2.stats().rejected == 1);
        // A sane new run still switches after the hostile one.
        out = r.feed(mk(25, 0, "boot\n", kFlagResyncStart), 300);
        CHECK_HAS(out, "start ground_ms=300 run=00000019 offset=0 resync=1");
        CHECK_HAS(out, "held\n");  // old held flushed first
    }

    // ---- receipt cadence, deferred to a line boundary ----
    {
        Reassembler r;
        r.feed(mk(5, 0, "a\n"), 0);
        // 60 s receipt lands on the next line-complete feed.
        std::string out = r.feed(mk(5, 2, "b\n"), 60000);
        CHECK_HAS(out, "receipt ground_ms=60000");
        // Mid-line: no marker splits the line; it lands after \n.
        out = r.feed(mk(5, 4, "partial"), 120000);
        CHECK(out.find("receipt") == std::string::npos);
        out = r.feed(mk(5, 11, " rest\n"), 120100);
        CHECK_HAS(out, " rest\n=== air-log receipt");
        // 64 KiB of text earns a receipt too.
        Reassembler r2;
        uint64_t off = 0;
        std::string all;
        for (int i = 0; i < 200; i++) {
            const std::string t = std::string(511, 'x') + "\n";
            all += r2.feed(mk(5, off, t), 1000);
            off += t.size();
        }
        CHECK(all.find("receipt ground_ms=1000 run=00000005 offset=65536") !=
              std::string::npos);
        // finish: held flush + end marker, stats survive.
        Reassembler r3;
        r3.feed(mk(6, 0, "a\n"), 0);
        r3.feed(mk(6, 10, "b\n"), 0);
        out = r3.finish(500, "debug_off");
        CHECK_HAS(out, "gap");
        CHECK_HAS(out, "end ground_ms=500 reason=debug_off bytes=4 gaps=1");
        CHECK(r3.stats().bytes == 4);
        r3.reset();
        CHECK(r3.stats().bytes == 0 && !r3.segment_open());
    }

    // ---- gate: capability, enable/disable, loud lines ----
    {
        Gate g;
        // Unknown capability: nothing sent, nothing loud.
        auto a = g.tick(1000, true, true);
        CHECK(a.send == -1 && !a.loud_no_capability);
        // Old kestrel-air (info without logstream): loud once per
        // run, never sent the command.
        g.set_capability(Gate::Cap::Incapable, true);
        a = g.tick(1100, true, true);
        CHECK(a.send == -1 && a.loud_no_capability);
        a = g.tick(1200, true, true);
        CHECK(!a.loud_no_capability);
        g.air_run_changed();
        a = g.tick(1300, true, true);
        CHECK(a.loud_no_capability);  // new run, loud again
        // Debug off: no loud. Link down: no loud.
        g.air_run_changed();
        CHECK(!g.tick(1400, false, true).loud_no_capability);
        CHECK(!g.tick(1500, true, false).loud_no_capability);
        CHECK(g.tick(1600, true, true).loud_no_capability);
    }
    {
        // Stock air: loud once per link, not per run (it has none).
        Gate g;
        g.set_capability(Gate::Cap::Incapable, false);
        CHECK(g.tick(1000, true, true).loud_no_capability);
        CHECK(!g.tick(1100, true, true).loud_no_capability);
        g.tick(1200, true, false);
        CHECK(g.tick(1300, true, true).loud_no_capability);
    }
    {
        // Capable: enable on Debug+link+capability, proof on first
        // chunk, disable on Debug OFF, stats at the session end.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        // Debug off at first link: one idempotent probe disable
        // (restart case, pinned in its own timeline below), then
        // quiet - never per tick.
        CHECK(g.tick(1000, false, true).send == 0);
        CHECK(g.tick(1050, false, true).send == -1);
        CHECK(!g.commanded());
        CHECK(g.tick(1100, true, false).send == -1);   // link down
        auto a = g.tick(1200, true, true);
        CHECK(a.send == 1 && g.commanded() && !g.running());
        CHECK(g.tick(1300, true, true).send == -1);    // no resend spam
        a = g.on_chunk(1400);
        CHECK(a.running_proof && g.running());
        CHECK(!g.on_chunk(1500).running_proof);
        a = g.tick(1600, false, true);
        CHECK(a.send == 0 && a.stats_line && !g.commanded());
        // Capability first landing while Debug already on enables.
        Gate g2;
        CHECK(g2.tick(1000, true, true).send == -1);
        g2.set_capability(Gate::Cap::Capable);
        CHECK(g2.tick(1100, true, true).send == 1);
    }
    {
        // Commanded != running: loud once at 5 s, re-armed by a
        // resend (link flap / run change), proof clears it.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(1000, true, true).send == 1);
        CHECK(!g.tick(5999, true, true).loud_not_running);
        CHECK(g.tick(6000, true, true).loud_not_running);
        CHECK(!g.tick(7000, true, true).loud_not_running);
        g.air_run_changed();
        CHECK(g.tick(7100, true, true).send == 1);  // resend
        CHECK(!g.tick(12099, true, true).loud_not_running);
        CHECK(g.tick(12100, true, true).loud_not_running);
        CHECK(g.on_chunk(12200).running_proof);
        CHECK(!g.tick(20000, true, true).loud_not_running);
    }
    {
        // Flap mid-catch-up (regression): enable, catch-up chunks,
        // link drops (stats), relink resends, resync chunk is a
        // fresh running proof, no not-running loud in between.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(1000, true, true).send == 1);
        CHECK(g.on_chunk(1100).running_proof);
        auto a = g.tick(2000, true, false);  // link down mid-catch-up
        CHECK(a.stats_line && a.send == -1);
        CHECK(!g.tick(9000, true, false).loud_not_running);
        g.set_capability(Gate::Cap::Unknown);  // clear_air_info
        a = g.tick(9500, true, true);          // link up, info pending
        CHECK(a.send == -1);                   // never blind
        g.set_capability(Gate::Cap::Capable);  // info lands
        a = g.tick(9600, true, true);
        CHECK(a.send == 1);                    // resend on relink
        CHECK(g.on_chunk(9700).running_proof); // resync chunk
        // Disable owed across a link drop goes out on relink.
        g.tick(10000, false, false);
        CHECK(g.tick(10100, false, true).send == 0);
        CHECK(!g.commanded());
    }
    {
        // Debug toggle spam: each real transition sends once.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        int sends = 0;
        for (int i = 0; i < 10; i++) {
            auto a = g.tick(1000 + i * 100, i % 2 == 0, true);
            if (a.send >= 0) sends++;
            CHECK(a.send == (i % 2 == 0 ? 1 : 0));
        }
        CHECK(sends == 10);
        // Send failure: enable retries after backoff, not at once;
        // a failed disable stays owed.
        Gate g2;
        g2.set_capability(Gate::Cap::Capable);
        CHECK(g2.tick(1000, true, true).send == 1);
        g2.send_failed(1000, 1);
        CHECK(g2.tick(1100, true, true).send == -1);
        CHECK(g2.tick(2000, true, true).send == 1);
        CHECK(g2.tick(2100, false, true).send == 0);
        g2.send_failed(2100, 0);
        CHECK(g2.commanded());
        CHECK(g2.tick(2200, false, true).send == -1);
        CHECK(g2.tick(3100, false, true).send == 0);
    }

    {
        // Verifier timeline: ground restart, Debug OFF, capable
        // air still streaming. One idempotent disable on
        // link-up/capability-landing, once per link/run.
        Gate g;  // fresh process, Debug OFF throughout
        CHECK(g.tick(1000, false, true).send == -1);  // cap unknown
        g.set_capability(Gate::Cap::Capable);          // info lands
        auto a = g.tick(1100, false, true);
        CHECK(a.send == 0 && !g.commanded() && !a.stats_line);
        CHECK(g.tick(1200, false, true).send == -1);  // once, no spam
        CHECK(g.tick(5000, false, true).send == -1);
        // Link flap: once per link again.
        g.tick(6000, false, false);
        g.set_capability(Gate::Cap::Unknown);
        CHECK(g.tick(6100, false, true).send == -1);  // info pending
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(6200, false, true).send == 0);
        CHECK(g.tick(6300, false, true).send == -1);
        // Air run change: once per run again.
        g.air_run_changed();
        CHECK(g.tick(6400, false, true).send == 0);
        CHECK(g.tick(6500, false, true).send == -1);
        // Incapable air: never sent anything, probe or not.
        Gate g2;
        g2.set_capability(Gate::Cap::Incapable, true);
        CHECK(g2.tick(1000, false, true).send == -1);
        g2.air_run_changed();
        CHECK(g2.tick(1100, false, true).send == -1);
        // Probe send failure re-arms the probe after backoff;
        // commanded stays false (we never commanded a stream).
        Gate g3;
        g3.set_capability(Gate::Cap::Capable);
        CHECK(g3.tick(1000, false, true).send == 0);
        g3.send_failed(1000, 0);
        CHECK(!g3.commanded());
        CHECK(g3.tick(1100, false, true).send == -1);  // backoff
        CHECK(g3.tick(2000, false, true).send == 0);   // retry
        CHECK(g3.tick(2100, false, true).send == -1);
    }
    {
        // Verifier timeline: chunks while not commanded - loud
        // once + disable; the end chunk answering our own
        // disable inside the grace window is neither.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        g.tick(1000, false, true);  // probe disable sent at 1000
        auto a = g.on_chunk(1100);  // in-flight / end chunk
        CHECK(!a.loud_uncommanded && a.send == -1);
        a = g.on_chunk(1000 + Gate::kDisableGraceMs + 1);
        CHECK(a.loud_uncommanded && a.send == 0);  // still streaming
        a = g.on_chunk(1000 + Gate::kDisableGraceMs + 200);
        CHECK(!a.loud_uncommanded && a.send == -1);  // grace again
        // No disable sent yet (chunk beats the tick): loud +
        // disable at once, loud only once per link/run.
        Gate g2;
        g2.set_capability(Gate::Cap::Capable);
        a = g2.on_chunk(500);
        CHECK(a.loud_uncommanded && a.send == 0 && !g2.commanded());
        CHECK(g2.tick(600, false, true).send == -1);  // probe spent
        g2.air_run_changed();
        a = g2.on_chunk(1000 + Gate::kDisableGraceMs + 1000);
        CHECK(a.loud_uncommanded && a.send == 0);  // new run, loud again
        // Unknown/incapable capability: loud, but no 0x42 sent on
        // a chunk's say-so alone.
        Gate g3;
        a = g3.on_chunk(500);
        CHECK(a.loud_uncommanded && a.send == -1);
        Gate g4;
        g4.set_capability(Gate::Cap::Incapable, true);
        a = g4.on_chunk(500);
        CHECK(a.loud_uncommanded && a.send == -1);
        // Commanded stream: chunks are the running proof, never
        // uncommanded; after Debug OFF disable, its end chunk
        // inside grace is quiet.
        Gate g5;
        g5.set_capability(Gate::Cap::Capable);
        g5.tick(0, false, true);           // probe disable
        CHECK(g5.tick(100, true, true).send == 1);
        a = g5.on_chunk(200);
        CHECK(a.running_proof && !a.loud_uncommanded && a.send == -1);
        CHECK(g5.tick(300, false, true).send == 0);  // Debug OFF
        a = g5.on_chunk(400);              // air's end chunk
        CHECK(!a.loud_uncommanded && a.send == -1);
    }

    // ---- writer: sidecar beside the SD log, Debug OFF closes ----
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "air_log_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    {
        std::string sd = (dir / "fpvOS_20261216_120000.log").string();
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        w.submit(mk(7, 0, "air one\n", kFlagResyncStart));
        w.submit(mk(7, 8, "air two\n"));
        w.tick(1000);
        CHECK(w.writing());
        CHECK(w.current_sidecar() == sd + ".air.log");
        std::string body = read_file(sd + ".air.log");
        CHECK_HAS(body, "start ground_ms=1000 run=00000007 offset=0 resync=1");
        CHECK_HAS(body, "air one\nair two\n");
        enabled = false;
        w.tick(2000);
        CHECK(!w.writing());
        body = read_file(sd + ".air.log");
        CHECK_HAS(body, "end ground_ms=2000 reason=debug_off bytes=16 "
                        "gaps=0");
        CHECK(w.stats().bytes == 16);
        // Toggle spam: a new Debug session is a new sidecar.
        sd = (dir / "fpvOS_20261216_120100.log").string();
        enabled = true;
        w.submit(mk(7, 16, "air three\n", kFlagResyncStart));
        w.tick(3000);
        CHECK(read_file(sd + ".air.log").find("air three") !=
              std::string::npos);
        enabled = false;
        w.tick(4000);
    }
    {
        // Card absent (no SD log): chunks held bounded, late card
        // opens the sidecar and drains them.
        std::string sd;
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        w.submit(mk(8, 0, "held one\n", kFlagResyncStart));
        w.tick(1000);
        CHECK(!w.writing());
        sd = (dir / "fpvOS_20261216_120200.log").string();
        w.tick(2000);
        CHECK(w.writing());
        CHECK_HAS(read_file(sd + ".air.log"), "held one\n");
        enabled = false;
        w.tick(3000);
    }
    {
        // Card full mid-stream (regression): the sidecar path is
        // blocked (a directory sits there), opens fail loud and
        // retry; unblocked, the queued stream lands gap-marked
        // where the intake bound dropped oldest.
        std::string sd = (dir / "fpvOS_20261216_120300.log").string();
        fs::create_directories(sd + ".air.log");
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        uint64_t off = 0;
        for (int i = 0; i < 600; i++) {  // > 256 KiB queued
            const std::string t = std::string(511, 'x') + "\n";
            w.submit(mk(9, off, t, i == 0 ? kFlagResyncStart : 0));
            off += t.size();
        }
        w.tick(1000);
        CHECK(!w.writing());
        CHECK(w.stats().queue_dropped_chunks > 0);
        fs::remove_all(sd + ".air.log");
        for (int i = 0; i < 10; i++) w.tick(2000 + i * 500);
        CHECK(w.writing());
        const std::string body = read_file(sd + ".air.log");
        CHECK_HAS(body, "=== air-log start");
        // Start offset is past the dropped head: the join is
        // visible, and the drop is in the stats, never silent.
        CHECK(body.find("offset=0 resync=") == std::string::npos);
        CHECK(w.stats().dropped() > 0);
        enabled = false;
        w.tick(9000);
    }
    {
        // Rotation: the SD log path changes mid-session (sd_log
        // reopen), the old sidecar closes behind an end marker
        // and queued chunks carry into the new one.
        std::string sd = (dir / "fpvOS_20261216_120400.log").string();
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        w.submit(mk(10, 0, "before\n", kFlagResyncStart));
        w.tick(1000);
        const std::string first = sd + ".air.log";
        sd = (dir / "fpvOS_20261216_120500.log").string();
        w.submit(mk(10, 7, "after\n"));
        w.tick(2000);
        CHECK_HAS(read_file(first), "reason=rotate");
        CHECK_HAS(read_file(sd + ".air.log"), "after\n");
        enabled = false;
        w.tick(3000);
    }
    {
        // Session cap: 16 MiB then stop loud, file bounded.
        std::string sd = (dir / "fpvOS_20261216_120600.log").string();
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        uint64_t off = 0;
        const std::string t = std::string(511, 'y') + "\n";
        for (int i = 0; i < 40000 && !w.capped(); i++) {
            w.submit(mk(11, off, t, i == 0 ? kFlagResyncStart : 0));
            off += t.size();
            if (i % 100 == 99) w.tick(1000 + i);
        }
        for (int i = 0; i < 20 && !w.capped(); i++) w.tick(50000 + i);
        CHECK(w.capped() && !w.writing());
        const auto size = fs::file_size(sd + ".air.log");
        CHECK(size <= Writer::kMaxSessionBytes + 256);
        CHECK_HAS(read_file(sd + ".air.log"), "reason=cap");
        enabled = false;
        w.tick(60000);
    }
    {
        // Verifier timeline: writer flush at exit - queued
        // chunks + pending land behind reason=exit, fsynced and
        // closed, with no tick after the last submit.
        std::string sd = (dir / "fpvOS_20261216_120700.log").string();
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        w.submit(mk(12, 0, "before tick\n", kFlagResyncStart));
        w.flush(1000);  // no tick at all: opens, drains, closes
        CHECK(!w.writing());
        std::string body = read_file(sd + ".air.log");
        CHECK_HAS(body, "before tick\n");
        CHECK_HAS(body, "end ground_ms=1000 reason=exit");
        CHECK(w.stats().bytes == 12);
        // Mid-session: ticked text plus a queued tail.
        sd = (dir / "fpvOS_20261216_120800.log").string();
        Writer w2([&] { return sd; }, [&] { return enabled; }, false);
        w2.submit(mk(12, 0, "ticked\n", kFlagResyncStart));
        w2.tick(2000);
        CHECK(w2.writing());
        w2.submit(mk(12, 7, "queued tail\n"));
        w2.flush(3000);
        body = read_file(sd + ".air.log");
        CHECK_HAS(body, "ticked\nqueued tail\n");
        CHECK_HAS(body, "end ground_ms=3000 reason=exit bytes=19");
        CHECK(!w2.writing() && w2.stats().bytes == 19);
    }
    {
        // Verifier timeline: blocked card write/fsync - submit()
        // and stats() (the radio thread) do not wait behind it.
        // The write hook blocks the writer inside tick(); intake
        // must stay live, and the chunk submitted during the
        // block lands on the next tick.
        std::string sd = (dir / "fpvOS_20261216_120900.log").string();
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        std::atomic<bool> in_write{false}, release{false}, hooked{false};
        w.set_write_hook_for_test([&] {
            if (hooked.exchange(true)) return;  // block once only
            in_write = true;
            while (!release.load())
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(1));
        });
        w.submit(mk(13, 0, "first\n", kFlagResyncStart));
        std::thread writer([&] { w.tick(1000); });
        while (!in_write.load())
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        const auto t0 = std::chrono::steady_clock::now();
        w.submit(mk(13, 6, "during block\n"));
        const Stats s = w.stats();
        const bool wr = w.writing();
        const std::string sc = w.current_sidecar();
        const auto waited = std::chrono::duration_cast<
            std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0).count();
        CHECK(waited < 200);       // not behind the blocked card
        CHECK(s.bytes == 6);       // snapshot published pre-write
        CHECK(wr && sc == sd + ".air.log");
        release = true;
        writer.join();
        w.set_write_hook_for_test(nullptr);
        w.tick(2000);
        const std::string body = read_file(sd + ".air.log");
        CHECK_HAS(body, "first\nduring block\n");
        enabled = false;
        w.tick(3000);
    }
    {
        // Verifier round2: a refused plain chunk is counted in
        // the writer stats (the ground stats/close lines print
        // rejected= from here) and said loud once by the writer.
        std::string sd = (dir / "fpvOS_20261216_121000.log").string();
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        w.submit(mk(14, 0, "head\n", kFlagResyncStart));
        w.submit(mk(14, 5 + 2ull * 1024 * 1024, "far\n"));
        w.submit(mk(14, 5, "real\n"));
        w.tick(1000);
        CHECK(w.stats().rejected == 1);
        const std::string body = read_file(sd + ".air.log");
        CHECK_HAS(body, "head\nreal\n");
        CHECK(body.find("far\n") == std::string::npos);
        enabled = false;
        w.tick(2000);  // close line carries rejected=1
        CHECK(w.stats().rejected == 1);
    }
    fs::remove_all(dir);

    printf("air_log_test: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
