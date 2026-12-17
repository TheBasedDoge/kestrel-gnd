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
#include <cstdlib>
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
// v2 by default (tail = offset + text unless given); v1 helper
// for the old-air acceptance timeline.
static std::vector<uint8_t> payload(uint8_t flags, uint32_t run,
                                    uint64_t offset, uint32_t dropped,
                                    const std::string& text,
                                    uint64_t tail = UINT64_MAX) {
    std::vector<uint8_t> pl(kChunkHeader);
    pl[0] = kMsgLog;
    pl[1] = kWireVersion;
    pl[2] = flags;
    pl[3] = 0;
    for (int i = 0; i < 4; i++) pl[4 + i] = (run >> (8 * i)) & 0xFF;
    for (int i = 0; i < 8; i++) pl[8 + i] = (offset >> (8 * i)) & 0xFF;
    for (int i = 0; i < 4; i++) pl[16 + i] = (dropped >> (8 * i)) & 0xFF;
    if (tail == UINT64_MAX) tail = offset + text.size();
    for (int i = 0; i < 8; i++) pl[20 + i] = (tail >> (8 * i)) & 0xFF;
    pl.insert(pl.end(), text.begin(), text.end());
    return pl;
}
static std::vector<uint8_t> payload_v1(uint8_t flags, uint32_t run,
                                       uint64_t offset, uint32_t dropped,
                                       const std::string& text) {
    std::vector<uint8_t> pl(kChunkHeaderV1);
    pl[0] = kMsgLog;
    pl[1] = kWireVersionV1;
    pl[2] = flags;
    pl[3] = 0;
    for (int i = 0; i < 4; i++) pl[4 + i] = (run >> (8 * i)) & 0xFF;
    for (int i = 0; i < 8; i++) pl[8 + i] = (offset >> (8 * i)) & 0xFF;
    for (int i = 0; i < 4; i++) pl[16 + i] = (dropped >> (8 * i)) & 0xFF;
    pl.insert(pl.end(), text.begin(), text.end());
    return pl;
}
static Chunk mk2(uint32_t run, uint64_t offset, const std::string& text,
                 uint8_t flags, uint64_t tail, uint32_t dropped = 0) {
    Chunk c;
    c.flags = flags;
    c.run_id = run;
    c.offset = offset;
    c.dropped_before = dropped;
    c.tail_offset = tail;
    c.has_tail = true;
    c.text = text;
    return c;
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
        bad = pl; bad[1] = 3;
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
          "=== air-log start v=2 ground_ms=100 run=000000ab offset=5 "
          "resync=1 proof=0 catchup=0 catchup_done=0 ===\n");
    CHECK(start_marker(100, 0xab, 5, false, 4096, true) ==
          "=== air-log start v=2 ground_ms=100 run=000000ab offset=5 "
          "resync=0 proof=1 tail=4096 lag=4091 catchup=1 "
          "catchup_done=0 ===\n");
    CHECK(gap_marker(100, 0xab, 5, 9, 4) ==
          "=== air-log gap v=2 ground_ms=100 run=000000ab expected=5 "
          "got=9 dropped=4 catchup=0 catchup_done=0 ===\n");
    CHECK(receipt_marker(100, 0xab, 5) ==
          "=== air-log receipt v=2 ground_ms=100 run=000000ab offset=5 "
          "proof=0 catchup=0 catchup_done=0 ===\n");
    CHECK(end_marker(100, 0xab, "debug_off", 12, 1, kTailUnknown, 17) ==
          "=== air-log end v=2 ground_ms=100 run=000000ab offset=17 "
          "catchup=0 catchup_done=0 reason=debug_off complete=0 "
          "proof=0 bytes=12 gaps=1 cursor=17 ===\n");
    CHECK(end_marker(100, 0xab, "air_end", 12, 0, 17, 17, true) ==
          "=== air-log end v=2 ground_ms=100 run=000000ab offset=17 "
          "tail=17 lag=0 catchup=0 catchup_done=1 reason=air_end "
          "complete=1 proof=1 bytes=12 gaps=0 cursor=17 ===\n");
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
        CHECK_HAS(out, "=== air-log start v=2 ground_ms=1000 "
                       "run=00000001 offset=0 resync=1 proof=0");
        CHECK_HAS(out, "=== air-log receipt v=2 ground_ms=1000 "
                       "run=00000001 offset=0 proof=0 catchup=0");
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
        CHECK_HAS(out, "receipt v=2 ground_ms=1400");
        CHECK(r.stats().bytes == 14);
    }

    // ---- out-of-order hold, drain, gap timeout ----
    {
        Reassembler r;
        // A plain first chunk (no resync_start) marks resync=0:
        // the grader reads a dropped head off this, not offset.
        CHECK_HAS(r.feed(mk(2, 0, "a\n"), 0),
                  "start v=2 ground_ms=0 run=00000002 offset=0 resync=0 proof=0");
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
        CHECK_HAS(out, "gap v=2 ground_ms=3000 run=00000002 expected=8 "
                       "got=12 dropped=4");
        CHECK_HAS(out, "receipt v=2 ground_ms=3000");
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
        CHECK_HAS(out, "start v=2 ground_ms=200 run=0000000b offset=0 resync=1");
        CHECK_HAS(out, "new boot\n");
        CHECK(r.run_id() == 11 && r.expected() == 9);
        // Rotation resetting the offset under one run: new segment.
        out = r.feed(mk(11, 0, "rotated\n", kFlagRotation), 300);
        CHECK_HAS(out, "start v=2 ground_ms=300 run=0000000b offset=0 resync=0");
        CHECK_HAS(out, "rotated\n");
        // End flag closes the segment behind an end marker.
        out = r.feed(mk(11, 8, "bye\n", kFlagEnd), 400);
        CHECK_HAS(out, "bye\n");
        CHECK_HAS(out, "end v=2 ground_ms=400 run=0000000b");
        CHECK_HAS(out, "reason=air_end");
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
        CHECK_HAS(out, "gap v=2 ground_ms=100 run=00000014 expected=8 "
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
        CHECK_HAS(out, "start v=2 ground_ms=0 run=00000015 offset=4096 resync=1");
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
        CHECK_HAS(out, "gap v=2 ground_ms=100 run=00000016 expected=5 "
                       "got=100 dropped=95");
        CHECK_HAS(out, "tail\n");
        CHECK_HAS(out, "end v=2 ground_ms=100 run=00000016");
        CHECK_HAS(out, "reason=air_end");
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

    // ---- run111 C13/C14: flagged jump bound vs tail/backlog ----
    {
        // v2: a >1 MiB loss confessed by GAP with tail covering
        // the jump gap-marks and continues (backlog sanity).
        const uint64_t jump = 2ull * 1024 * 1024;
        Reassembler r;
        r.feed(mk2(26, 0, "head\n", kFlagResyncStart, 5), 0);
        std::string out = r.feed(mk2(26, 5 + jump, "after\n", kFlagGap,
                                     5 + jump + 6, (uint32_t)jump), 100);
        CHECK_HAS(out, "gap v=2 ground_ms=100 run=0000001a expected=5 "
                       "got=2097157 dropped=2097152");
        CHECK_HAS(out, "tail=2097163 lag=6");
        CHECK_HAS(out, "after\n");
        CHECK(r.stats().rejected == 0 && r.stats().gaps == 1);
        out = r.feed(mk2(26, 5 + jump + 6, "next\n", 0,
                         5 + jump + 11), 200);
        CHECK(out == "next\n");
        // C13 timeline: flagged absurd offset (2^39, tail small)
        // is refused, real stream not wedged into dup-trim.
        Reassembler r13;
        r13.feed(mk2(26, 0, "head\n", kFlagResyncStart, 5), 0);
        out = r13.feed(mk2(26, 1ull << 39, "evil\n", kFlagGap,
                           5, 0), 100);
        CHECK(out.empty() && r13.stats().rejected == 1);
        CHECK(r13.expected() == 5);
        out = r13.feed(mk2(26, 5, "real\n", 0, 10), 200);
        CHECK(out == "real\n");
        // v1 (no tail): flagged jump past kMaxAhead+catchup is
        // refused; the streak requests a cursor resync (C14)
        // instead of wedging behind a lost flag chunk forever.
        Reassembler r14;
        r14.feed(mk(26, 0, "head\n", kFlagResyncStart), 0);
        for (int i = 0; i < 3; i++) {
            out = r14.feed(mk(26, 5 + jump + (uint64_t)i * 6,
                              "far\n", i == 0 ? kFlagGap : 0,
                              (uint32_t)jump), 100 + i);
            CHECK(out.empty());
        }
        CHECK(r14.stats().rejected == 3);
        uint32_t rr; uint64_t re;
        CHECK(r14.take_resync_request(&rr, &re));
        CHECK(rr == 26 && re == 5);
        Reassembler::Rejected rej;
        CHECK(r14.take_rejected_loud(&rej));  // streak trigger loud
        // Cursor resync lands: air re-sends from expected.
        out = r14.feed(mk(26, 5, "resumed\n", kFlagResyncStart), 500);
        CHECK_HAS(out, "resumed\n");
        CHECK(r14.expected() == 13);
        // Plain far chunk refused, loud once, count in stats.
        Reassembler r4;
        r4.feed(mk(26, 0, "head\n", kFlagResyncStart), 0);
        out = r4.feed(mk(26, 5 + jump, "far\n"), 100);
        CHECK(out.empty() && r4.stats().rejected == 1);
        CHECK(r4.take_rejected_loud(&rej));
        CHECK(rej.run_id == 26 && rej.offset == 5 + jump &&
              rej.flags == 0 && rej.expected == 5);
        out = r4.feed(mk(26, 5, "real\n"), 300);
        CHECK(out == "real\n");
        // kMaxOffset stays absolute, flags or not.
        out = r4.feed(mk(26, (1ull << 40) + jump, "evil\n",
                         kFlagGap | kFlagEnd), 400);
        CHECK(out.empty() && r4.stats().rejected == 2);
        CHECK(r4.segment_open() && r4.expected() == 10);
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
        CHECK_HAS(out, "start v=2 ground_ms=100 run=00000017 offset=0 resync=1");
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
        CHECK_HAS(out, "start v=2 ground_ms=300 run=00000019 offset=0 resync=1");
        CHECK_HAS(out, "held\n");  // old held flushed first
    }

    // ---- receipt cadence, deferred to a line boundary ----
    {
        Reassembler r;
        r.feed(mk(5, 0, "a\n"), 0);
        // 60 s receipt lands on the next line-complete feed.
        std::string out = r.feed(mk(5, 2, "b\n"), 60000);
        CHECK_HAS(out, "receipt v=2 ground_ms=60000");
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
        CHECK(all.find("receipt v=2 ground_ms=1000 run=00000005 offset=65536") !=
              std::string::npos);
        // finish: held flush + end marker, stats survive.
        Reassembler r3;
        r3.feed(mk(6, 0, "a\n"), 0);
        r3.feed(mk(6, 10, "b\n"), 0);
        out = r3.finish(500, "debug_off");
        CHECK_HAS(out, "gap");
        CHECK_HAS(out, "end v=2 ground_ms=500 run=00000006 offset=12");
        CHECK_HAS(out, "reason=debug_off complete=0 proof=0 bytes=4 gaps=1");
        CHECK(r3.stats().bytes == 4);
        r3.reset();
        CHECK(r3.stats().bytes == 0 && !r3.segment_open());
    }

    // ---- gate: capability, enable/disable, loud lines ----
    {
        Gate g;
        // Unknown capability: nothing sent, nothing loud.
        auto a = g.tick(1000, true, true, true);
        CHECK(a.send == -1 && !a.loud_no_capability);
        // Old kestrel-air (info without logstream): loud once per
        // run, never sent the command.
        g.set_capability(Gate::Cap::Incapable, true);
        a = g.tick(1100, true, true, true);
        CHECK(a.send == -1 && a.loud_no_capability);
        a = g.tick(1200, true, true, true);
        CHECK(!a.loud_no_capability);
        g.air_run_changed();
        a = g.tick(1300, true, true, true);
        CHECK(a.loud_no_capability);  // new run, loud again
        // Debug off: no loud. Link down: no loud.
        g.air_run_changed();
        CHECK(!g.tick(1400, false, true, true).loud_no_capability);
        CHECK(!g.tick(1500, true, false, true).loud_no_capability);
        CHECK(g.tick(1600, true, true, true).loud_no_capability);
    }
    {
        // Stock air: loud once per link, not per run (it has none).
        Gate g;
        g.set_capability(Gate::Cap::Incapable, false);
        CHECK(g.tick(1000, true, true, true).loud_no_capability);
        CHECK(!g.tick(1100, true, true, true).loud_no_capability);
        g.tick(1200, true, false, true);
        CHECK(g.tick(1300, true, true, true).loud_no_capability);
    }
    {
        // Capable: enable on Debug+link+capability, proof on first
        // chunk, disable on Debug OFF, stats at the session end.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        // Debug off at first link: one idempotent probe disable
        // (restart case, pinned in its own timeline below), then
        // quiet - never per tick.
        CHECK(g.tick(1000, false, true, true).send == 0);
        CHECK(g.tick(1050, false, true, true).send == -1);
        CHECK(!g.commanded());
        CHECK(g.tick(1100, true, false, true).send == -1);   // link down
        auto a = g.tick(1200, true, true, true);
        CHECK(a.send == 1 && g.commanded() && !g.running());
        CHECK(g.tick(1300, true, true, true).send == -1);    // no resend spam
        a = g.on_chunk(1400, Gate::ChunkKind::Text, true);
        CHECK(a.running_proof && g.running());
        CHECK(!g.on_chunk(1500, Gate::ChunkKind::Text, true).running_proof);
        a = g.tick(1600, false, true, true);
        CHECK(a.send == 0 && a.stats_line && !g.commanded());
        // Capability first landing while Debug already on enables.
        Gate g2;
        CHECK(g2.tick(1000, true, true, true).send == -1);
        g2.set_capability(Gate::Cap::Capable);
        CHECK(g2.tick(1100, true, true, true).send == 1);
    }
    {
        // C8 timeline: commanded != running loud at 2.5 s
        // accumulated, enable retry after loud at bounded rate,
        // text proof clears it, silence expires running.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(1000, true, true, true).send == 1);
        CHECK(!g.tick(3499, true, true, true).loud_not_running);
        CHECK(g.tick(3500, true, true, true).loud_not_running);
        CHECK(!g.tick(4000, true, true, true).loud_not_running);
        // Retry enable 5 s after loud, not per tick.
        CHECK(g.tick(8499, true, true, true).send == -1);
        CHECK(g.tick(8500, true, true, true).send == 1);
        CHECK(g.on_chunk(8600, Gate::ChunkKind::Text, true).running_proof);
        CHECK(g.running());
        // Heartbeat maintains liveness once running.
        g.on_chunk(10000, Gate::ChunkKind::Proof, true);
        CHECK(!g.tick(12499, true, true, true).loud_not_running);
        CHECK(g.running());
        // Proof-then-silence: running expires, loud fires.
        auto a2 = g.tick(12501, true, true, true);
        CHECK(a2.running_expired && a2.loud_not_running);
        CHECK(!g.running());
    }
    {
        // C8 timeline: 4 s flap cannot evade loud - silence
        // accumulates across flaps (120 s of flapping in audit).
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(0, true, true, true).send == 1);
        bool loud = false;
        for (int i = 1; i <= 30 && !loud; i++) {
            g.tick(i * 4000 - 2000, true, false, true);  // down 2 s
            auto a = g.tick(i * 4000, true, true, true); // up, resend
            if (a.loud_not_running) loud = true;
            a = g.tick(i * 4000 + 1999, true, true, true);
            if (a.loud_not_running) loud = true;
        }
        CHECK(loud);
        // Zero-text / proof alone never sets RUNNING, but it
        // is liveness (B1): loud is 2.5 s after the proof,
        // not after the enable.
        Gate g2;
        g2.set_capability(Gate::Cap::Capable);
        CHECK(g2.tick(0, true, true, true).send == 1);
        auto a = g2.on_chunk(500, Gate::ChunkKind::Proof, true);
        CHECK(!a.running_proof && !g2.running());
        a = g2.on_chunk(600, Gate::ChunkKind::Other, true);
        CHECK(!a.running_proof && !g2.running());
        CHECK(!g2.tick(2999, true, true, true).loud_not_running);
        CHECK(g2.tick(3000, true, true, true).loud_not_running);
        // Text chunk with sidecar not writing is not RUNNING.
        Gate g3;
        g3.set_capability(Gate::Cap::Capable);
        CHECK(g3.tick(0, true, true, true).send == 1);
        a = g3.on_chunk(500, Gate::ChunkKind::Text, false);
        CHECK(!a.running_proof && !g3.running());
    }
    {
        // C11 timeline: no-card/capped sidecar - do not command,
        // loud transition once, resume on writing; commanded
        // stream is disabled when writing stops.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        auto a = g.tick(1000, true, true, false);
        CHECK(a.send == -1 && a.loud_sidecar && !g.commanded());
        a = g.tick(1100, true, true, false);
        CHECK(a.send == -1 && !a.loud_sidecar);
        a = g.tick(1200, true, true, true);   // card lands
        CHECK(a.send == 1 && g.commanded());
        CHECK(g.on_chunk(1300, Gate::ChunkKind::Text, true).running_proof);
        a = g.tick(1400, true, true, false);  // card pulled/capped
        CHECK(a.send == 0 && a.loud_sidecar && !g.commanded());
        a = g.tick(1500, true, true, true);   // writing resumes
        CHECK(a.send == 1 && g.commanded());
    }
    {
        // C8 timeline: enable send failure reaches
        // commanded!=running loud, retries after backoff.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(1000, true, true, true).send == 1);
        g.send_failed(1000, 1);
        CHECK(g.commanded());
        CHECK(g.tick(1100, true, true, true).send == -1);
        CHECK(g.tick(2000, true, true, true).send == 1);
        g.send_failed(2000, 1);
        CHECK(g.tick(3500, true, true, true).loud_not_running);
    }
    {
        // Flap mid-catch-up (regression): enable, catch-up chunks,
        // link drops (stats), relink resends, resync chunk is a
        // fresh running proof, no not-running loud in between.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(1000, true, true, true).send == 1);
        CHECK(g.on_chunk(1100, Gate::ChunkKind::Text, true).running_proof);
        auto a = g.tick(2000, true, false, true);  // link down mid-catch-up
        CHECK(a.stats_line && a.send == -1);
        CHECK(!g.tick(9000, true, false, true).loud_not_running);
        g.set_capability(Gate::Cap::Unknown);  // clear_air_info
        a = g.tick(9500, true, true, true);          // link up, info pending
        CHECK(a.send == -1);                   // never blind
        g.set_capability(Gate::Cap::Capable);  // info lands
        a = g.tick(9600, true, true, true);
        CHECK(a.send == 1);                    // resend on relink
        CHECK(g.on_chunk(9700, Gate::ChunkKind::Text, true).running_proof); // resync chunk
        // Disable owed across a link drop goes out on relink.
        g.tick(10000, false, false, true);
        CHECK(g.tick(10100, false, true, true).send == 0);
        CHECK(!g.commanded());
    }
    {
        // Debug toggle spam: each real transition sends once.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        int sends = 0;
        for (int i = 0; i < 10; i++) {
            auto a = g.tick(1000 + i * 100, i % 2 == 0, true, true);
            if (a.send >= 0) sends++;
            CHECK(a.send == (i % 2 == 0 ? 1 : 0));
        }
        CHECK(sends == 10);
        // Send failure: enable retries after backoff, not at once;
        // a failed disable stays owed.
        Gate g2;
        g2.set_capability(Gate::Cap::Capable);
        CHECK(g2.tick(1000, true, true, true).send == 1);
        g2.send_failed(1000, 1);
        CHECK(g2.tick(1100, true, true, true).send == -1);
        CHECK(g2.tick(2000, true, true, true).send == 1);
        CHECK(g2.tick(2100, false, true, true).send == 0);
        g2.send_failed(2100, 0);
        CHECK(g2.commanded());
        CHECK(g2.tick(2200, false, true, true).send == -1);
        CHECK(g2.tick(3100, false, true, true).send == 0);
    }

    {
        // Verifier timeline: ground restart, Debug OFF, capable
        // air still streaming. One idempotent disable on
        // link-up/capability-landing, once per link/run.
        Gate g;  // fresh process, Debug OFF throughout
        CHECK(g.tick(1000, false, true, true).send == -1);  // cap unknown
        g.set_capability(Gate::Cap::Capable);          // info lands
        auto a = g.tick(1100, false, true, true);
        CHECK(a.send == 0 && !g.commanded() && !a.stats_line);
        CHECK(g.tick(1200, false, true, true).send == -1);  // once, no spam
        CHECK(g.tick(5000, false, true, true).send == -1);
        // Link flap: once per link again.
        g.tick(6000, false, false, true);
        g.set_capability(Gate::Cap::Unknown);
        CHECK(g.tick(6100, false, true, true).send == -1);  // info pending
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(6200, false, true, true).send == 0);
        CHECK(g.tick(6300, false, true, true).send == -1);
        // Air run change: once per run again.
        g.air_run_changed();
        CHECK(g.tick(6400, false, true, true).send == 0);
        CHECK(g.tick(6500, false, true, true).send == -1);
        // Incapable air: never sent anything, probe or not.
        Gate g2;
        g2.set_capability(Gate::Cap::Incapable, true);
        CHECK(g2.tick(1000, false, true, true).send == -1);
        g2.air_run_changed();
        CHECK(g2.tick(1100, false, true, true).send == -1);
        // Probe send failure re-arms the probe after backoff;
        // commanded stays false (we never commanded a stream).
        Gate g3;
        g3.set_capability(Gate::Cap::Capable);
        CHECK(g3.tick(1000, false, true, true).send == 0);
        g3.send_failed(1000, 0);
        CHECK(!g3.commanded());
        CHECK(g3.tick(1100, false, true, true).send == -1);  // backoff
        CHECK(g3.tick(2000, false, true, true).send == 0);   // retry
        CHECK(g3.tick(2100, false, true, true).send == -1);
    }
    {
        // Verifier timeline: chunks while not commanded - loud
        // once + disable; the end chunk answering our own
        // disable inside the grace window is neither.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        g.tick(1000, false, true, true);  // probe disable sent at 1000
        auto a = g.on_chunk(1100, Gate::ChunkKind::Text, true);  // in-flight / end chunk
        CHECK(!a.loud_uncommanded && a.send == -1);
        a = g.on_chunk(1000 + Gate::kDisableGraceMs + 1, Gate::ChunkKind::Text, true);
        CHECK(a.loud_uncommanded && a.send == 0);  // still streaming
        a = g.on_chunk(1000 + Gate::kDisableGraceMs + 200, Gate::ChunkKind::Text, true);
        CHECK(!a.loud_uncommanded && a.send == -1);  // grace again
        // No disable sent yet (chunk beats the tick): loud +
        // disable at once, loud only once per link/run.
        Gate g2;
        g2.set_capability(Gate::Cap::Capable);
        a = g2.on_chunk(500, Gate::ChunkKind::Text, true);
        CHECK(a.loud_uncommanded && a.send == 0 && !g2.commanded());
        CHECK(g2.tick(600, false, true, true).send == -1);  // probe spent
        g2.air_run_changed();
        a = g2.on_chunk(1000 + Gate::kDisableGraceMs + 1000, Gate::ChunkKind::Text, true);
        CHECK(a.loud_uncommanded && a.send == 0);  // new run, loud again
        // C17 timeline: unknown/incapable-recorded streaming -
        // chunk evidence updates capability, loud once, disable
        // attempted at a bounded rate.
        Gate g3;
        a = g3.on_chunk(500, Gate::ChunkKind::Text, true);
        CHECK(a.loud_uncommanded && a.send == 0);
        CHECK(g3.capability() == Gate::Cap::Capable);
        a = g3.on_chunk(600, Gate::ChunkKind::Text, true);
        CHECK(a.send == -1);  // bounded rate / grace
        Gate g4;
        g4.set_capability(Gate::Cap::Incapable, true);
        a = g4.on_chunk(500, Gate::ChunkKind::Text, true);
        CHECK(a.loud_uncommanded && a.send == 0);
        CHECK(g4.capability() == Gate::Cap::Capable);
        // Commanded stream: chunks are the running proof, never
        // uncommanded; after Debug OFF disable, its end chunk
        // inside grace is quiet.
        Gate g5;
        g5.set_capability(Gate::Cap::Capable);
        g5.tick(0, false, true, true);           // probe disable
        CHECK(g5.tick(100, true, true, true).send == 1);
        a = g5.on_chunk(200, Gate::ChunkKind::Text, true);
        CHECK(a.running_proof && !a.loud_uncommanded && a.send == -1);
        CHECK(g5.tick(300, false, true, true).send == 0);  // Debug OFF
        a = g5.on_chunk(400, Gate::ChunkKind::Text, true);              // air's end chunk
        CHECK(!a.loud_uncommanded && a.send == -1);
    }


    // ---- run111 wire contract v2: v1+v2 parse, enable payload ----
    {
        Chunk c;
        const auto v2 = payload(kFlagProof, 0x11223344, 100, 3,
                                "", 4096);
        CHECK(parse_chunk(v2.data(), v2.size(), &c));
        CHECK(c.version == 2 && c.has_tail && c.tail_offset == 4096);
        CHECK(c.is_proof() && !c.is_heartbeat() && c.is_liveness());
        const auto hb = payload(kFlagHeartbeat, 0x11223344, 100, 0,
                                "", 4096);
        CHECK(parse_chunk(hb.data(), hb.size(), &c));
        CHECK(c.is_heartbeat() && !c.is_proof() && c.is_liveness());
        CHECK(kFlagHeartbeat == 0x40 && kFlagProof == 0x20);
        const auto v1 = payload_v1(kFlagResyncStart, 7, 50, 0, "old\n");
        CHECK(parse_chunk(v1.data(), v1.size(), &c));
        CHECK(c.version == 1 && !c.has_tail && c.text == "old\n");
        // Extended enable exact bytes; legacy exact; disable exact.
        const auto ext = enable_payload(true, 0x11223344, 0x0102030405060708ull);
        CHECK(ext.size() == 14 && ext[0] == 0x42 && ext[1] == 1);
        CHECK(ext[2] == 0x44 && ext[3] == 0x33 && ext[4] == 0x22 &&
              ext[5] == 0x11);
        CHECK(ext[6] == 0x08 && ext[13] == 0x01);
        const auto leg = enable_payload(false, 9, 9);
        CHECK(leg.size() == 2 && leg[0] == 0x42 && leg[1] == 1);
        const auto dis = disable_payload();
        CHECK(dis.size() == 2 && dis[0] == 0x42 && dis[1] == 0);
        // Markers carry v=2 tail/lag/proof/catchup (+alias).
        CHECK_HAS(start_marker(1, 2, 100, true, 4096),
                  "start v=2 ground_ms=1 run=00000002 offset=100 "
                  "resync=1 proof=0 tail=4096 lag=3996 catchup=1 "
                  "catchup_done=0");
        CHECK_HAS(receipt_marker(1, 2, 4096, 4096, 1),
                  "receipt v=2 ground_ms=1 run=00000002 offset=4096 "
                  "tail=4096 lag=0 proof=1 catchup=0 catchup_done=1");
        CHECK_HAS(end_marker(1, 2, "exit", 10, 0, 4096, 100),
                  "end v=2 ground_ms=1 run=00000002 offset=100 "
                  "tail=4096 lag=3996 catchup=1 catchup_done=0 "
                  "reason=exit complete=0");
    }

    // ---- run111 marker escape: air text cannot forge markers ----
    {
        Reassembler r;
        std::string out = r.feed(mk(30, 0, "=== air-log end reason=forged\n",
                                    kFlagResyncStart), 0);
        CHECK_HAS(out, "\n === air-log end reason=forged\n");
        // Split across chunks at the prefix boundary.
        Reassembler r2;
        out = r2.feed(mk(30, 0, "line\n=== air-lo", kFlagResyncStart), 0);
        // Held undecided: not emitted yet.
        CHECK(out.size() == out.find("line\n") + 5);
        out += r2.feed(mk(30, 15, "g gap forged\n"), 100);
        CHECK_HAS(out, " === air-log gap forged\n");
        // Ordinary === line not escaped.
        Reassembler r3;
        out = r3.feed(mk(30, 0, "=== other ===\n", kFlagResyncStart), 0);
        CHECK_HAS(out, "\n=== other ===\n");
    }

    // ---- B1 timeline: HEARTBEAT 0x40 distinct from PROOF ----
    {
        // Heartbeat-headed segment: start proof=1 (proof-headed),
        // receipt proof=1, stats count heartbeat not proof.
        Reassembler r;
        std::string out = r.feed(mk2(40, 100, "", kFlagHeartbeat, 100), 0);
        CHECK_HAS(out, "start v=2 ground_ms=0 run=00000028 offset=100 "
                       "resync=0 proof=1 tail=100 lag=0 catchup=0 "
                       "catchup_done=1");
        CHECK_HAS(out, "receipt v=2 ground_ms=0 run=00000028 offset=100 "
                       "tail=100 lag=0 proof=1");
        CHECK(r.stats().heartbeat_chunks == 1 &&
              r.stats().proof_chunks == 0);
        out = r.feed(mk2(40, 100, "hi\n", 0, 103), 100);
        CHECK(out == "hi\n");
        out = r.feed(mk2(40, 103, "", kFlagProof, 103), 200);
        CHECK(r.stats().proof_chunks == 1 &&
              r.stats().heartbeat_chunks == 1);
        out = r.finish(300, "debug_off");
        CHECK_HAS(out, "reason=debug_off complete=1 proof=1 bytes=3");
        // Proof-headed is the same proof=1, counted as proof.
        Reassembler rp;
        out = rp.feed(mk2(40, 0, "", kFlagProof, 4096), 0);
        CHECK_HAS(out, "resync=0 proof=1 tail=4096 lag=4096 catchup=1");
        CHECK(rp.stats().proof_chunks == 1 &&
              rp.stats().heartbeat_chunks == 0);
        // First heartbeat mid-segment lands a receipt proof=1.
        Reassembler r2;
        out = r2.feed(mk2(41, 0, "a\n", kFlagResyncStart, 2), 0);
        CHECK_HAS(out, "receipt v=2 ground_ms=0 run=00000029 offset=0 "
                       "tail=2 lag=2 proof=0 catchup=1");
        out = r2.feed(mk2(41, 2, "", kFlagHeartbeat, 2), 1000);
        CHECK_HAS(out, "receipt v=2 ground_ms=1000 run=00000029 "
                       "offset=2 tail=2 lag=0 proof=1 catchup=0");
        CHECK(r2.stats().heartbeat_chunks == 1);
        // Gate: idle heartbeats are liveness, never RUNNING.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(0, true, true, true).send == 1);
        for (uint64_t t = 500; t <= 3500; t += 1000) {
            auto a = g.on_chunk(t, Gate::ChunkKind::Heartbeat, true);
            CHECK(!a.running_proof && !g.running());
        }
        CHECK(!g.tick(5999, true, true, true).loud_not_running);
        CHECK(g.tick(6000, true, true, true).loud_not_running);
        // Uncommanded heartbeat: capability evidence, loud+disable.
        Gate g2;
        auto a2 = g2.on_chunk(500, Gate::ChunkKind::Heartbeat, true);
        CHECK(a2.loud_uncommanded && a2.send == 0);
        CHECK(g2.capability() == Gate::Cap::Capable);
    }

    // ---- B4 timelines: silence clock pauses on flap ----
    {
        // Relink tick: no false loud, air answers the resend.
        Gate g;
        g.set_capability(Gate::Cap::Capable);
        CHECK(g.tick(0, true, true, true).send == 1);
        CHECK(g.on_chunk(100, Gate::ChunkKind::Text, true).running_proof);
        g.tick(1000, true, false, true);          // flap down, bank 900
        CHECK(!g.tick(19000, true, false, true).loud_not_running);
        auto a = g.tick(20000, true, true, true); // relink + resend
        CHECK(a.send == 1 && !a.loud_not_running);
        CHECK(!g.tick(21000, true, true, true).loud_not_running);
        g.on_chunk(21400, Gate::ChunkKind::Heartbeat, true);
        CHECK(!g.running());  // heartbeat is not running proof
        CHECK(!g.tick(23899, true, true, true).loud_not_running);
        CHECK(g.tick(23900, true, true, true).loud_not_running);
        // Banked silence near the bound: grace, then loud at
        // grace expiry if unanswered (accumulated only).
        Gate g2;
        g2.set_capability(Gate::Cap::Capable);
        CHECK(g2.tick(0, true, true, true).send == 1);
        g2.tick(2400, true, false, true);         // bank 2400
        a = g2.tick(10000, true, true, true);     // relink resend
        CHECK(a.send == 1 && !a.loud_not_running);
        CHECK(!g2.tick(11499, true, true, true).loud_not_running);
        CHECK(g2.tick(11500, true, true, true).loud_not_running);
        // Same, answered inside grace: no loud, bank cleared.
        Gate g3;
        g3.set_capability(Gate::Cap::Capable);
        CHECK(g3.tick(0, true, true, true).send == 1);
        g3.tick(2400, true, false, true);
        CHECK(g3.tick(10000, true, true, true).send == 1);
        g3.on_chunk(11400, Gate::ChunkKind::Proof, true);
        CHECK(!g3.tick(13000, true, true, true).loud_not_running);
        // Rapid flapping cannot defer a due loud forever: grace
        // is once per silence episode.
        Gate g4;
        g4.set_capability(Gate::Cap::Capable);
        CHECK(g4.tick(0, true, true, true).send == 1);
        g4.tick(2400, true, false, true);
        CHECK(!g4.tick(10000, true, true, true).loud_not_running);
        g4.tick(11000, true, false, true);        // bank 3400 total
        CHECK(g4.tick(12000, true, true, true).loud_not_running);
        // Resync grace requested while unlinked is not burned
        // by unlinked time; it arms on relink.
        Gate g7;
        g7.set_capability(Gate::Cap::Capable);
        CHECK(g7.tick(0, true, true, true).send == 1);
        g7.tick(2400, true, false, true);
        g7.request_resync();
        CHECK(!g7.tick(5000, true, false, true).loud_not_running);
        CHECK(!g7.tick(10000, true, true, true).loud_not_running);
        CHECK(!g7.tick(11499, true, true, true).loud_not_running);
        CHECK(g7.tick(11500, true, true, true).loud_not_running);
        // Unlinked / sidecar-blocked / debug-off time excluded.
        Gate g5;
        g5.set_capability(Gate::Cap::Capable);
        CHECK(!g5.tick(100000, true, false, true).loud_not_running);
        CHECK(g5.tick(100000, true, true, true).send == 1);
        CHECK(!g5.tick(102499, true, true, true).loud_not_running);
        CHECK(g5.tick(102500, true, true, true).loud_not_running);
        Gate g6;
        g6.set_capability(Gate::Cap::Capable);
        CHECK(g6.tick(0, true, true, false).loud_sidecar);
        CHECK(!g6.tick(100000, true, true, false).loud_not_running);
        CHECK(g6.tick(100100, true, true, true).send == 1);
        CHECK(!g6.tick(102599, true, true, true).loud_not_running);
        CHECK(g6.tick(102600, true, true, true).loud_not_running);
    }

    // ---- B5 timelines: flagged jump bound non-vacuous ----
    {
        const uint64_t absurd = 1ull << 39;
        // Tail-declared absurd offset=tail=2^39, existing segment.
        Reassembler r;
        r.feed(mk2(50, 0, "head\n", kFlagResyncStart, 5), 0);
        std::string out = r.feed(mk2(50, absurd, "evil\n", kFlagGap,
                                     absurd), 100);
        CHECK(out.empty() && r.stats().rejected == 1);
        CHECK(r.expected() == 5 && r.segment_open());
        out = r.feed(mk2(50, 5, "real\n", 0, 10), 200);
        CHECK(out == "real\n");
        // Streak of absurd flagged jumps requests resync.
        Reassembler rs;
        rs.feed(mk2(50, 0, "head\n", kFlagResyncStart, 5), 0);
        for (int i = 0; i < 3; i++)
            CHECK(rs.feed(mk2(50, absurd + (uint64_t)i, "evil\n",
                              kFlagGap, absurd + (uint64_t)i),
                          100 + i).empty());
        uint32_t rr; uint64_t re;
        CHECK(rs.take_resync_request(&rr, &re));
        CHECK(rr == 50 && re == 5);
        // New segment at offset=tail=2^39: refused, no segment,
        // streak resync (legacy catch-up re-anchors), sane lands.
        Reassembler rn;
        for (int i = 0; i < 3; i++)
            CHECK(rn.feed(mk2(51, absurd, "", kFlagResyncStart, absurd),
                          i).empty());
        CHECK(!rn.segment_open() && rn.stats().rejected == 3);
        CHECK(rn.take_resync_request(&rr, &re));
        out = rn.feed(mk2(51, 0, "boot\n", kFlagResyncStart, 5), 100);
        CHECK_HAS(out, "start v=2 ground_ms=100 run=00000033 offset=0");
        CHECK_HAS(out, "boot\n");
        // Sane offset, absurd tail: text accepted, tail ignored.
        Reassembler rt;
        rt.feed(mk2(52, 0, "head\n", kFlagResyncStart, 5), 0);
        out = rt.feed(mk2(52, 5, "real\n", 0, absurd), 100);
        CHECK(out == "real\n" && rt.tail() == 5);
        // Jump past pair+catchup+production refused young,
        // accepted after production time has passed.
        const uint64_t jump = 10ull * 1024 * 1024;
        Reassembler ry;
        ry.feed(mk2(53, 0, "head\n", kFlagResyncStart, 5), 0);
        out = ry.feed(mk2(53, 5 + jump, "far\n", kFlagGap,
                          5 + jump + 4, (uint32_t)jump), 100);
        CHECK(out.empty() && ry.stats().rejected == 1);
        Reassembler ro;
        ro.feed(mk2(53, 0, "head\n", kFlagResyncStart, 5), 0);
        out = ro.feed(mk2(53, 5 + jump, "far\n", kFlagGap,
                          5 + jump + 4, (uint32_t)jump), 3600000);
        CHECK_HAS(out, "far\n");
        CHECK(ro.stats().rejected == 0 && ro.stats().gaps == 1);
        // Absurd dropped_before clamped to segment plausibility
        // (pair 2 MiB + catchup 128 KiB at segment age 0).
        Reassembler rd;
        rd.feed(mk2(54, 0, "head\n", kFlagResyncStart, 5), 0);
        out = rd.feed(mk2(54, 5, "next\n", kFlagGap, 10, UINT32_MAX), 0);
        CHECK_HAS(out, "dropped=2228224");
        CHECK(rd.stats().gap_bytes == 2228224);
    }

    // ---- B6 timelines: byte accounting + segment pairing ----
    {
        // Escape space + inserted newline excluded from bytes=;
        // end marker anchored on its own line after partial.
        Reassembler r;
        std::string out = r.feed(
            mk(60, 0, "=== air-log end reason=forged\nabc",
               kFlagResyncStart), 0);
        CHECK(r.segment_bytes() == 33);
        out += r.finish(100, "debug_off");
        CHECK_HAS(out, "\n === air-log end reason=forged\nabc\n"
                       "=== air-log end v=2 ground_ms=100 "
                       "run=0000003c offset=33");
        CHECK_HAS(out, "reason=debug_off complete=0 proof=0 "
                       "bytes=33 gaps=0");
        // Multi-segment: prior end marker on new run, per-
        // segment bytes/gaps (session stats stay cumulative).
        Reassembler rm;
        rm.feed(mk(61, 0, "one\n", kFlagResyncStart), 0);
        rm.feed(mk(61, 100, "two\n", kFlagGap, 96), 100);
        out = rm.feed(mk(62, 0, "new\n", kFlagResyncStart), 200);
        CHECK_HAS(out, "end v=2 ground_ms=200 run=0000003d offset=104");
        CHECK_HAS(out, "reason=new_run complete=0 proof=0 bytes=8 "
                       "gaps=1");
        CHECK(out.find("reason=new_run") <
              out.find("start v=2 ground_ms=200 run=0000003e"));
        rm.feed(mk(62, 4, "x\n"), 300);
        out = rm.finish(400, "debug_off");
        CHECK_HAS(out, "run=0000003e offset=6");
        CHECK_HAS(out, "bytes=6 gaps=0");  // not cumulative 14/1
        CHECK(rm.stats().bytes == 14 && rm.stats().gaps == 1);
        // air_end closes; finish adds no duplicate end marker.
        Reassembler re2;
        re2.feed(mk2(63, 0, "", kFlagHeartbeat, 0), 0);
        out = re2.feed(mk2(63, 0, "", kFlagEnd, 0), 100);
        CHECK_HAS(out, "end v=2 ground_ms=100 run=0000003f offset=0 "
                       "tail=0 lag=0 catchup=0 catchup_done=1 "
                       "reason=air_end complete=1 proof=1 bytes=0 "
                       "gaps=0");
        CHECK(re2.finish(200, "debug_off").empty());
        // Marker fixture sample for the grader worker: exact
        // lines printed, and pinned by the checks below.
        Reassembler fx;
        std::string all;
        all += fx.feed(mk2(0x2a, 4096, "", kFlagResyncStart, 8192),
                       1000);
        all += fx.feed(mk2(0x2a, 4096, "air line\n", 0, 8192), 1100);
        all += fx.feed(mk2(0x2a, 8192, "tail line\n", kFlagGap, 8202,
                           4087), 1200);
        all += fx.feed(mk2(0x2a, 8202, "", kFlagHeartbeat, 8202), 2200);
        all += fx.feed(mk2(0x2a, 8202, "", kFlagEnd, 8202), 2300);
        printf("marker-fixture begin\n%smarker-fixture end\n",
               all.c_str());
        CHECK_HAS(all, "=== air-log start v=2 ground_ms=1000 "
                       "run=0000002a offset=4096 resync=1 proof=0 "
                       "tail=8192 lag=4096 catchup=1 catchup_done=0 "
                       "===\n");
        CHECK_HAS(all, "=== air-log receipt v=2 ground_ms=1000 "
                       "run=0000002a offset=4096 tail=8192 lag=4096 "
                       "proof=0 catchup=1 catchup_done=0 ===\n");
        CHECK_HAS(all, "=== air-log gap v=2 ground_ms=1200 "
                       "run=0000002a expected=4105 got=8192 "
                       "dropped=4087 tail=8202 lag=10 catchup=1 "
                       "catchup_done=0 ===\n");
        CHECK_HAS(all, "=== air-log receipt v=2 ground_ms=2200 "
                       "run=0000002a offset=8202 tail=8202 lag=0 "
                       "proof=1 catchup=0 catchup_done=1 ===\n");
        CHECK_HAS(all, "=== air-log end v=2 ground_ms=2300 "
                       "run=0000002a offset=8202 tail=8202 lag=0 "
                       "catchup=0 catchup_done=1 reason=air_end "
                       "complete=1 proof=1 bytes=19 gaps=1 "
                       "cursor=8202 ===\n");
    }

    // ---- B7 timelines: RUNNING/liveness only on accepted ----
    // Driven through the shared seam (note_arrival Other ->
    // writer reassembler verdict -> poll_accepted), exactly
    // as the radio housekeeping drives it. Arrival text
    // presence alone must never set RUNNING or clear banked
    // silence: commanded != running past 2.5 s is loud.
    {
        namespace fs7 = std::filesystem;
        const fs7::path dir7 =
            fs7::temp_directory_path() / "air_log_test_b7";
        fs7::remove_all(dir7);
        fs7::create_directories(dir7);
        const uint64_t absurd = 1ull << 39;
        struct Seam {
            std::string sd;
            bool enabled = true;
            Gate gate;
            Writer writer;
            int polls = 0;
            AcceptedEvidence ev;
            Gate::Actions last;
            explicit Seam(const std::string& path)
                : sd(path),
                  writer([this] { return sd; },
                         [this] { return enabled; }, false) {
                gate.set_capability(Gate::Cap::Capable);
            }
            Gate::Actions arrive(const Chunk& c, uint64_t t) {
                return note_arrival(gate, writer, c, t, true);
            }
            Gate::Actions pump(uint64_t t) {
                writer.tick(t);
                polls = 0;
                last = Gate::Actions{};
                AcceptedEvidence e;
                Gate::Actions a;
                while (poll_accepted(gate, writer, t, true, &e, &a)) {
                    polls++;
                    ev = e;
                    last = a;
                }
                return last;
            }
            Gate::Actions arrive_pump(const Chunk& c, uint64_t t) {
                arrive(c, t);
                return pump(t);
            }
        };
        auto seam_path = [&](const char* name) {
            return (dir7 / name).string();
        };

        // B7 timeline: rejected absurd text never RUNNING /
        // liveness, and the rejected streak still resyncs.
        {
            Seam s(seam_path("b7_absurd.log"));
            CHECK(s.gate.tick(0, true, true, true).send == 1);
            for (uint64_t t : {100ull, 1000ull, 2000ull}) {
                auto aa = s.arrive(
                    mk2(70, absurd, "evil\n", kFlagGap, absurd), t);
                CHECK(!aa.running_proof && !aa.loud_uncommanded &&
                      aa.send == -1);
                auto a = s.pump(t);
                CHECK(s.polls == 0 && !a.running_proof &&
                      !s.gate.running());
            }
            CHECK(s.writer.stats().rejected == 3);
            uint32_t rr;
            uint64_t re;
            CHECK(s.writer.take_resync_request(&rr, &re));
            CHECK(!s.gate.tick(2499, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(2500, true, true, true)
                      .loud_not_running);
        }
        // B7 timeline: duplicate consumed-offset text never
        // refreshes; a partial-overlap suffix does.
        {
            Seam s(seam_path("b7_duplicate.log"));
            CHECK(s.gate.tick(0, true, true, true).send == 1);
            auto a = s.arrive_pump(
                mk2(71, 0, "one\n", kFlagResyncStart, 4), 100);
            CHECK(s.polls == 1 &&
                  s.ev.kind == Gate::ChunkKind::Text &&
                  s.ev.offset == 0 && a.running_proof &&
                  s.gate.running());
            for (uint64_t t : {1000ull, 2000ull}) {
                a = s.arrive_pump(
                    mk2(71, 0, "one\n", kFlagResyncStart, 4), t);
                CHECK(s.polls == 0 && !a.running_proof &&
                      s.gate.running());
            }
            CHECK(!s.gate.tick(2599, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(2600, true, true, true)
                      .loud_not_running);
            CHECK(s.gate.tick(2601, true, true, true)
                      .running_expired);
            CHECK(!s.gate.running());
            a = s.arrive_pump(mk2(71, 2, "e\ntwo\n", 0, 8), 2700);
            CHECK(s.polls == 1 && a.running_proof &&
                  s.gate.running());
            CHECK(!s.gate.tick(5199, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(5200, true, true, true)
                      .loud_not_running);
        }
        // B7 timeline: accepted-after-rejected sets RUNNING;
        // a later rejected chunk neither clears nor refreshes.
        {
            Seam s(seam_path("b7_accepted_after_rejected.log"));
            CHECK(s.gate.tick(0, true, true, true).send == 1);
            s.arrive_pump(mk2(72, absurd, "evil\n", kFlagGap, absurd),
                          100);
            CHECK(s.polls == 0 && !s.gate.running());
            auto a = s.arrive_pump(
                mk2(72, 0, "one\n", kFlagResyncStart, 4), 1000);
            CHECK(s.polls == 1 && a.running_proof &&
                  s.gate.running());
            s.arrive_pump(mk2(72, absurd, "evil\n", kFlagGap, absurd),
                          2000);
            CHECK(s.polls == 0 && s.gate.running());
            CHECK(!s.gate.tick(3499, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(3500, true, true, true)
                      .loud_not_running);
        }
        // B7 timeline: proof-at-absurd (and heartbeat-at-
        // absurd) never liveness; proof/heartbeat at the
        // cursor are liveness, never RUNNING (B1 preserved).
        {
            Seam s(seam_path("b7_proof_absurd.log"));
            CHECK(s.gate.tick(0, true, true, true).send == 1);
            s.arrive_pump(mk2(73, absurd, "", kFlagProof, absurd),
                          100);
            CHECK(s.polls == 0 && !s.gate.running());
            s.arrive_pump(
                mk2(73, absurd, "", kFlagHeartbeat, absurd), 1000);
            CHECK(s.polls == 0 && !s.gate.running());
            CHECK(!s.gate.tick(2499, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(2500, true, true, true)
                      .loud_not_running);
            auto a = s.arrive_pump(mk2(73, 0, "", kFlagProof, 0),
                                   2600);
            CHECK(s.polls == 1 &&
                  s.ev.kind == Gate::ChunkKind::Proof &&
                  !a.running_proof && !s.gate.running());
            a = s.arrive_pump(mk2(73, 0, "", kFlagHeartbeat, 0),
                              4000);
            CHECK(s.polls == 1 &&
                  s.ev.kind == Gate::ChunkKind::Heartbeat &&
                  !a.running_proof && !s.gate.running());
            CHECK(!s.gate.tick(6499, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(6500, true, true, true)
                      .loud_not_running);
        }
        // B7 timeline: stale/ahead proof and heartbeat do not
        // refresh; at-cursor proof does.
        {
            Seam s(seam_path("b7_proof_stale.log"));
            CHECK(s.gate.tick(0, true, true, true).send == 1);
            s.arrive_pump(mk2(74, 0, "one\n", kFlagResyncStart, 4),
                          100);
            CHECK(s.gate.running());
            s.arrive_pump(mk2(74, 0, "", kFlagProof, 4), 1000);
            CHECK(s.polls == 0);
            s.arrive_pump(mk2(74, 2, "", kFlagHeartbeat, 4), 1100);
            CHECK(s.polls == 0);
            s.arrive_pump(mk2(74, 100, "", kFlagProof, 100), 1200);
            CHECK(s.polls == 0);
            s.arrive_pump(mk2(74, 100, "", kFlagHeartbeat, 100),
                          1300);
            CHECK(s.polls == 0);
            auto a = s.arrive_pump(mk2(74, 4, "", kFlagProof, 4),
                                   1400);
            CHECK(s.polls == 1 &&
                  s.ev.kind == Gate::ChunkKind::Proof &&
                  !a.running_proof && s.gate.running());
            CHECK(!s.gate.tick(3899, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(3900, true, true, true)
                      .loud_not_running);
        }
        // B7 timeline: end handling - absurd end never clears
        // RUNNING, accepted end does and restarts silence
        // once, repeated ends never defer the loud.
        {
            Seam s(seam_path("b7_end.log"));
            CHECK(s.gate.tick(0, true, true, true).send == 1);
            s.arrive_pump(mk2(75, 0, "one\n", kFlagResyncStart, 4),
                          100);
            CHECK(s.gate.running());
            s.arrive_pump(mk2(75, absurd, "", kFlagEnd, absurd),
                          1000);
            CHECK(s.polls == 0 && s.gate.running());
            auto a = s.arrive_pump(mk2(75, 4, "", kFlagEnd, 4),
                                   1500);
            CHECK(s.polls == 1 &&
                  s.ev.kind == Gate::ChunkKind::End &&
                  !a.running_proof && !s.gate.running());
            for (uint64_t t : {2000ull, 3000ull}) {
                s.arrive_pump(mk2(75, 4, "", kFlagEnd, 4), t);
                CHECK(s.polls == 0 && !s.gate.running());
            }
            CHECK(!s.gate.tick(3999, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(4000, true, true, true)
                      .loud_not_running);
            // Gate guard alone: repeated accepted ends reset
            // silence only once per liveness episode.
            Gate g;
            g.set_capability(Gate::Cap::Capable);
            CHECK(g.tick(0, true, true, true).send == 1);
            g.on_chunk(100, Gate::ChunkKind::Text, true);
            g.on_chunk(1000, Gate::ChunkKind::End, true);
            g.on_chunk(2000, Gate::ChunkKind::End, true);
            g.on_chunk(3000, Gate::ChunkKind::End, true);
            CHECK(!g.tick(3499, true, true, true).loud_not_running);
            CHECK(g.tick(3500, true, true, true).loud_not_running);
        }
        // B7 timeline: stale end behind the cursor is not
        // gate evidence, and the cursor end after it is a
        // consumed duplicate - RUNNING/silence unmoved.
        {
            Seam s(seam_path("b7_end_stale.log"));
            CHECK(s.gate.tick(0, true, true, true).send == 1);
            s.arrive_pump(mk2(76, 0, "one\n", kFlagResyncStart, 4),
                          100);
            CHECK(s.gate.running());
            s.arrive_pump(mk2(76, 0, "", kFlagEnd, 4), 1000);
            CHECK(s.polls == 0 && s.gate.running());
            s.arrive_pump(mk2(76, 4, "", kFlagEnd, 4), 2000);
            CHECK(s.polls == 0 && s.gate.running());
            CHECK(!s.gate.tick(2599, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(2600, true, true, true)
                      .loud_not_running);
        }
        // B7 timeline: uncommanded loud/disable still fires
        // on any chunk, accepted or not; accepted feedback
        // surfacing while uncommanded is stale and discarded,
        // so a later enable still needs fresh accepted text.
        {
            const Chunk chunks[] = {
                mk2(77, absurd, "evil\n", kFlagGap, absurd),
                mk2(77, absurd, "", kFlagProof, absurd),
                mk2(77, absurd, "", kFlagEnd, absurd),
                mk2(77, 0, "one\n", kFlagResyncStart, 4),
            };
            for (int i = 0; i < 4; i++) {
                Seam s(seam_path(
                    ("b7_uncommanded" + std::to_string(i) + ".log")
                        .c_str()));
                auto aa = s.arrive(chunks[i], 500);
                CHECK(aa.loud_uncommanded && aa.send == 0 &&
                      !aa.running_proof);
                CHECK(s.gate.capability() == Gate::Cap::Capable);
                s.pump(500);
                CHECK(s.polls == 0 && !s.gate.running() &&
                      !s.gate.commanded());
            }
            Seam s(seam_path("b7_uncommanded_stale.log"));
            auto aa = s.arrive(
                mk2(78, 0, "one\n", kFlagResyncStart, 4), 500);
            CHECK(aa.loud_uncommanded && aa.send == 0);
            s.pump(500);
            CHECK(s.polls == 0 && !s.gate.running());
            CHECK(s.gate.tick(600, true, true, true).send == 1);
            CHECK(!s.gate.running());
            CHECK(!s.gate.tick(3099, true, true, true)
                       .loud_not_running);
            CHECK(s.gate.tick(3100, true, true, true)
                      .loud_not_running);
            auto a = s.arrive_pump(mk2(78, 4, "two\n", 0, 8), 3200);
            CHECK(s.polls == 1 && a.running_proof &&
                  s.gate.running());
        }
        // B7 verdict pins: held/duplicate-held, gap proof at
        // the advanced cursor, zero-text resync/gap None,
        // proof+text precedence, consumed replay across an
        // end, resync at the closed cursor, rotation text.
        {
            Accepted acc;
            Reassembler r;
            r.feed(mk(80, 0, "one\n", kFlagResyncStart), 0, &acc);
            CHECK(acc.kind == AcceptedKind::Text);
            r.feed(mk(80, 0, "one\n", kFlagResyncStart), 100, &acc);
            CHECK(acc.kind == AcceptedKind::None);
            r.feed(mk(80, 100, "held\n"), 200, &acc);
            CHECK(acc.kind == AcceptedKind::Text);
            r.feed(mk(80, 100, "held\n"), 300, &acc);
            CHECK(acc.kind == AcceptedKind::None);
            r.feed(mk2(80, 100, "", kFlagProof, 100), 400, &acc);
            CHECK(acc.kind == AcceptedKind::None);
            Reassembler rg;
            rg.feed(mk2(80, 0, "one\n", kFlagResyncStart, 4), 0,
                    &acc);
            rg.feed(mk2(80, 100, "", kFlagProof | kFlagGap, 100),
                    100, &acc);
            CHECK(acc.kind == AcceptedKind::Proof);
            Reassembler rz;
            rz.feed(mk(80, 0, "one\n", kFlagResyncStart), 0, &acc);
            rz.feed(mk(80, 4, "", kFlagResyncStart), 100, &acc);
            CHECK(acc.kind == AcceptedKind::None);
            rz.feed(mk2(80, 100, "", kFlagGap, 100), 200, &acc);
            CHECK(acc.kind == AcceptedKind::None);
            rz.feed(mk(80, 0, "one\n", kFlagProof), 300, &acc);
            CHECK(acc.kind == AcceptedKind::None);
            Reassembler rc;
            rc.feed(mk(81, 0, "one\n", kFlagResyncStart), 0, &acc);
            CHECK(acc.kind == AcceptedKind::Text);
            rc.feed(mk(81, 4, "", kFlagEnd), 100, &acc);
            CHECK(acc.kind == AcceptedKind::End);
            rc.feed(mk(81, 0, "one\n", kFlagResyncStart), 200, &acc);
            CHECK(acc.kind == AcceptedKind::None);
            rc.feed(mk(81, 4, "", kFlagEnd), 300, &acc);
            CHECK(acc.kind == AcceptedKind::None);
            rc.feed(mk2(81, 4, "", kFlagProof, 4), 400, &acc);
            CHECK(acc.kind == AcceptedKind::Proof);
            rc.feed(mk(81, 4, "two\n"), 500, &acc);
            CHECK(acc.kind == AcceptedKind::Text);
            rc.feed(mk(81, 8, "bye\n", kFlagEnd), 600, &acc);
            CHECK(acc.kind == AcceptedKind::End);
            rc.feed(mk(82, 0, "new\n", kFlagResyncStart), 700, &acc);
            CHECK(acc.kind == AcceptedKind::Text);
            Reassembler rr2;
            rr2.feed(mk(83, 0, "old\n", kFlagResyncStart), 0, &acc);
            rr2.feed(mk(83, 0, "new\n", kFlagRotation), 100, &acc);
            CHECK(acc.kind == AcceptedKind::Text);
        }
        // B7 feedback discipline: a text burst coalesces to
        // the first proof, session close clears unpolled
        // evidence, sidecar-not-ok accepted text is liveness
        // but never RUNNING.
        {
            Seam s(seam_path("b7_burst.log"));
            CHECK(s.gate.tick(0, true, true, true).send == 1);
            s.arrive(mk2(84, 0, "one\n", kFlagResyncStart, 12), 100);
            s.arrive(mk2(84, 4, "two\n", 0, 12), 100);
            s.arrive(mk2(84, 8, "six\n", 0, 12), 100);
            auto a = s.pump(100);
            CHECK(s.polls == 1 && s.ev.offset == 0 &&
                  a.running_proof && s.gate.running());
            Seam sc(seam_path("b7_clear.log"));
            CHECK(sc.gate.tick(0, true, true, true).send == 1);
            sc.arrive(mk2(85, 0, "one\n", kFlagResyncStart, 4), 100);
            sc.writer.tick(100);  // accepted, feedback unpolled
            sc.enabled = false;
            sc.writer.tick(200);  // close clears it (B7)
            AcceptedEvidence e;
            Gate::Actions pa;
            CHECK(!poll_accepted(sc.gate, sc.writer, 300, true, &e,
                                 &pa));
            CHECK(!sc.gate.running());
            Seam ss(seam_path("b7_sidecar.log"));
            CHECK(ss.gate.tick(0, true, true, true).send == 1);
            ss.arrive(mk2(86, 0, "one\n", kFlagResyncStart, 4), 100);
            ss.writer.tick(100);
            CHECK(poll_accepted(ss.gate, ss.writer, 100, false, &e,
                                &pa));
            CHECK(e.kind == Gate::ChunkKind::Text &&
                  !pa.running_proof && !ss.gate.running());
            CHECK(!ss.gate.tick(2599, true, true, true)
                       .loud_not_running);
            CHECK(ss.gate.tick(2600, true, true, true)
                      .loud_not_running);
        }
        fs7::remove_all(dir7);
    }

    // ---- run111 C15 scanner per-feed work bound ----
    {
        // Garbage plausible headers: one feed CRCs at most the
        // bound, defers the rest, stats surface it.
        FrameScanner sc;
        std::vector<uint8_t> junk;
        for (int i = 0; i < 200; i++) {
            std::vector<uint8_t> f = {0xFE, 0xA5, 0, 1, 0, 0};
            const unsigned len16 = 500u << 4;
            f[4] = len16 & 0xFF; f[5] = len16 >> 8;
            f[2] = (uint8_t)(f[3] + f[4] + f[5]);
            f.insert(f.end(), 505, 0x55);
            junk.insert(junk.end(), f.begin(), f.end());
        }
        std::vector<Chunk> out;
        sc.feed(junk.data(), junk.size(), &out);
        CHECK(out.empty());
        CHECK(sc.stats().deferred >= 1);
        CHECK(sc.stats().crc_bytes <=
              FrameScanner::kMaxCrcBytesPerFeed + 1024);
        // Deferred work drains on empty feeds; bad streak resets.
        for (int i = 0; i < 40; i++) sc.feed(nullptr, 0, &out);
        CHECK(sc.stats().resets >= 1 || sc.carry() <=
              FrameScanner::kMaxCarry);
        // A real frame after garbage still lands.
        const auto good = frame(payload(kFlagResyncStart, 9, 0, 0,
                                        "after junk\n"));
        sc.feed(good.data(), good.size(), &out);
        for (int i = 0; i < 10 && out.empty(); i++)
            sc.feed(nullptr, 0, &out);
        CHECK(out.size() == 1 && out[0].text == "after junk\n");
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
        CHECK_HAS(body, "start v=2 ground_ms=1000 run=00000007 offset=0 resync=1");
        CHECK_HAS(body, "air one\nair two\n");
        enabled = false;
        w.tick(2000);
        CHECK(!w.writing());
        body = read_file(sd + ".air.log");
        CHECK_HAS(body, "end v=2 ground_ms=2000 run=00000007 offset=16");
        CHECK_HAS(body, "reason=debug_off complete=0 proof=0 bytes=16 "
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
        CHECK(w.stats().queue_dropped_bytes > 0);
        // C26: dropped() counts missing bytes once (gap_bytes),
        // queue drops reported separately, never double-counted.
        CHECK(w.stats().dropped() == w.stats().gap_bytes);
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
        const std::string cap_body = read_file(sd + ".air.log");
        CHECK_HAS(cap_body, "reason=cap");
        // B6 cap: end marker anchored on its own line, and
        // bytes= equals the air bytes in the file segment
        // (marker lines excluded, escape space excluded).
        const size_t cap_pos = cap_body.rfind("=== air-log end v=2");
        CHECK(cap_pos != std::string::npos && cap_pos > 0 &&
              cap_body[cap_pos - 1] == '\n');
        uint64_t counted = 0;
        for (size_t i = 0; i < cap_body.size();) {
            const size_t nl = cap_body.find('\n', i);
            const size_t end =
                nl == std::string::npos ? cap_body.size() : nl;
            const std::string line = cap_body.substr(i, end - i);
            if (line.rfind("=== air-log ", 0) != 0) {
                counted += line.size() + (nl == std::string::npos ? 0 : 1);
                if (line.rfind(" === air-log ", 0) == 0) counted -= 1;
            }
            if (nl == std::string::npos) break;
            i = nl + 1;
        }
        const size_t bpos = cap_body.rfind(" bytes=");
        CHECK(bpos != std::string::npos);
        CHECK(counted ==
              (uint64_t)strtoull(cap_body.c_str() + bpos + 7, nullptr, 10));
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
        CHECK_HAS(body, "end v=2 ground_ms=1000 run=0000000c");
        CHECK_HAS(body, "reason=exit");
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
        CHECK_HAS(body, "end v=2 ground_ms=3000 run=0000000c");
        CHECK_HAS(body, "reason=exit complete=0 proof=0 bytes=19");
        CHECK(!w2.writing() && w2.stats().bytes == 19);
    }
    {
        // Verifier timeline: blocked card write/fsync - submit(),
        // stats() and accepted-feedback poll (the radio thread,
        // B7) do not wait behind it. The write hook blocks the
        // writer inside tick(); intake must stay live, the
        // accepted evidence published pre-write must poll out,
        // and the chunk submitted during the block lands on
        // the next tick.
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
        AcceptedEvidence ev;
        const bool polled = w.take_accepted(&ev);  // B7, pre-write
        const auto waited = std::chrono::duration_cast<
            std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0).count();
        CHECK(waited < 200);       // not behind the blocked card
        CHECK(s.bytes == 6);       // snapshot published pre-write
        CHECK(wr && sc == sd + ".air.log");
        CHECK(polled && ev.kind == Gate::ChunkKind::Text &&
              ev.run_id == 13 && ev.offset == 0);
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

    {
        // C20 timeline: fsync failure marks the loss on reopen
        // with an fsync_loss gap marker, never clean concat.
        std::string sd = (dir / "fpvOS_20261216_121100.log").string();
        bool enabled = true;
        Writer w([&] { return sd; }, [&] { return enabled; }, false);
        w.submit(mk(15, 0, "before fsync\n", kFlagResyncStart));
        w.tick(1000);
        CHECK(w.writing() && !w.faulted());
        w.fail_next_fsync_for_test();
        w.tick(4000);  // sync due: forced failure closes + faults
        CHECK(!w.writing() && w.faulted());
        w.submit(mk(15, 13, "after reopen\n"));
        w.tick(5000);  // reopen writes the gap marker first
        CHECK(w.writing() && !w.faulted());
        const std::string body = read_file(sd + ".air.log");
        CHECK_HAS(body, "fsync_loss=1");
        CHECK(body.find("fsync_loss=1") <
              body.find("after reopen"));
        // Cursor known for extended enable.
        uint32_t cr; uint64_t ce;
        CHECK(w.cursor(&cr, &ce) && cr == 15 && ce == 26);
        enabled = false;
        w.tick(6000);
        CHECK(!w.faulted());
    }
    fs::remove_all(dir);

    printf("air_log_test: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
