#include "base/air_log.hpp"
#include "base/sd_log.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <thread>
#include <unistd.h>

namespace air_log {
namespace {

uint32_t load_u32le(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}
uint64_t load_u64le(const uint8_t* p) {
    return (uint64_t)load_u32le(p) | ((uint64_t)load_u32le(p + 4) << 32);
}
void store_u32le(std::vector<uint8_t>* v, uint32_t x) {
    for (int i = 0; i < 4; i++) v->push_back((uint8_t)(x >> (8 * i)));
}
void store_u64le(std::vector<uint8_t>* v, uint64_t x) {
    for (int i = 0; i < 8; i++) v->push_back((uint8_t)(x >> (8 * i)));
}
uint64_t steady_ms() {
    return (uint64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
bool write_all(int fd, const std::string& text, size_t* written) {
    size_t w = 0;
    while (w < text.size()) {
        const ssize_t r = write(fd, text.data() + w, text.size() - w);
        if (r <= 0) {
            if (r < 0 && errno == EINTR) continue;
            *written = w;
            return false;
        }
        w += (size_t)r;
    }
    *written = w;
    return true;
}
void append_tail_lag(std::string* s, uint64_t tail, uint64_t pos) {
    if (tail == kTailUnknown) return;
    char buf[96];
    snprintf(buf, sizeof buf, " tail=%llu lag=%llu",
             (unsigned long long)tail,
             (unsigned long long)(tail > pos ? tail - pos : 0));
    *s += buf;
}

}  // namespace

std::string sanitize(const uint8_t* p, size_t n) {
    std::string out;
    out.resize(n);
    for (size_t i = 0; i < n; i++) {
        const uint8_t c = p[i];
        out[i] = (c == '\n' || (c >= 0x20 && c <= 0x7e)) ? (char)c : '?';
    }
    return out;
}

bool parse_chunk(const uint8_t* pl, size_t n, Chunk* out) {
    if (!pl || !out || n < 2 || pl[0] != kMsgLog) return false;
    size_t header;
    if (pl[1] == kWireVersion) header = kChunkHeader;
    else if (pl[1] == kWireVersionV1) header = kChunkHeaderV1;
    else return false;
    if (n < header || n > header + kMaxText) return false;
    out->flags = pl[2];
    out->version = pl[1];
    out->run_id = load_u32le(pl + 4);
    out->offset = load_u64le(pl + 8);
    out->dropped_before = load_u32le(pl + 16);
    out->has_tail = pl[1] == kWireVersion;
    out->tail_offset = out->has_tail ? load_u64le(pl + 20) : 0;
    out->text = sanitize(pl + header, n - header);
    return true;
}

std::vector<uint8_t> enable_payload(bool cursor_known, uint32_t run_id,
                                    uint64_t expected) {
    std::vector<uint8_t> v = {kCmdLogs, 1};
    if (cursor_known) {
        store_u32le(&v, run_id);
        store_u64le(&v, expected);
    }
    return v;
}
std::vector<uint8_t> disable_payload() { return {kCmdLogs, 0}; }

uint32_t crc32c(const uint8_t* d, size_t n) {
    static uint32_t table[256];
    static const bool built = [] {
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++)
                c = (c & 1) ? (0x82F63B78u ^ (c >> 1)) : (c >> 1);
            table[i] = c;
        }
        return true;
    }();
    (void)built;
    uint32_t crc = 0;
    for (size_t i = 0; i < n; i++) crc = table[(crc ^ d[i]) & 0xFF] ^ (crc >> 8);
    return crc;
}

void FrameScanner::feed(const uint8_t* buf, size_t n, std::vector<Chunk>* out) {
    if (!out || (n && !buf)) return;
    if (n) buf_.append((const char*)buf, n);
    size_t i = 0;
    int crc_attempts = 0;
    size_t crc_bytes = 0;
    for (;;) {
        size_t pos = std::string::npos;
        for (size_t k = i; k + 1 < buf_.size(); k++) {
            if ((uint8_t)buf_[k] == 0xFE && (uint8_t)buf_[k + 1] == 0xA5) {
                pos = k;
                break;
            }
        }
        if (pos == std::string::npos) {
            const size_t keep =
                (!buf_.empty() && (uint8_t)buf_.back() == 0xFE) ? 1 : 0;
            stats_.resync_bytes += buf_.size() - keep - i;
            i = buf_.size() - keep;
            break;
        }
        stats_.resync_bytes += pos - i;
        i = pos;
        if (buf_.size() - i < 6) break;
        const uint8_t* b = (const uint8_t*)buf_.data() + i;
        const unsigned len16 = b[4] | (b[5] << 8);
        if ((uint8_t)(b[3] + b[4] + b[5]) != b[2]) {
            stats_.resync_bytes++;
            i++;
            continue;
        }
        const size_t body = len16 >> 4;
        if (body < 1 || body > kMaxBody) {
            stats_.resync_bytes++;
            i++;
            continue;
        }
        const size_t frame_len = body + 11;
        if (buf_.size() - i < frame_len) break;
        // A 0x60 body outside the chunk shape cannot be a log
        // frame: refuse without spending a CRC on it (C15).
        if (b[6] == kMsgLog &&
            (body < kChunkHeaderV1 || body > kChunkHeader + kMaxText)) {
            stats_.bad_chunk++;
            i++;
            continue;
        }
        // Per-feed work bound: defer the rest to the next feed
        // instead of CRC-ing garbage on the radio thread.
        if (crc_attempts >= kMaxCrcAttemptsPerFeed ||
            crc_bytes + frame_len > kMaxCrcBytesPerFeed) {
            stats_.deferred++;
            break;
        }
        crc_attempts++;
        crc_bytes += frame_len - 4;
        stats_.crc_bytes += frame_len - 4;
        if (crc32c(b, frame_len - 4) != load_u32le(b + frame_len - 4)) {
            stats_.bad_crc++;
            if (++bad_streak_ >= kBadCrcStreakReset) {
                // Garbage sync pinning the scanner: drop the
                // carry whole, counted; the next sync resyncs.
                stats_.resets++;
                stats_.overflow_drops += buf_.size() - i;
                buf_.clear();
                bad_streak_ = 0;
                return;
            }
            i++;
            continue;
        }
        bad_streak_ = 0;
        stats_.frames++;
        if (b[6] == kMsgLog) {
            Chunk chunk;
            if (parse_chunk(b + 6, body, &chunk)) {
                out->push_back(std::move(chunk));
                stats_.log_frames++;
            } else {
                stats_.bad_chunk++;
            }
        }
        i += frame_len;
    }
    buf_.erase(0, i);
    if (buf_.size() > kMaxCarry) {
        const size_t drop = buf_.size() - kMaxCarry;
        stats_.overflow_drops += drop;
        buf_.erase(0, drop);
    }
}

namespace {
// catchup=1 iff behind a known tail; catchup_done= alias is
// its inverse for a known tail, 0 when the tail is unknown
// (unknown is never proof of completeness).
void append_catchup(std::string* s, uint64_t tail, uint64_t pos) {
    char buf[64];
    snprintf(buf, sizeof buf, " catchup=%d catchup_done=%d",
             (tail != kTailUnknown && pos < tail) ? 1 : 0,
             (tail != kTailUnknown && pos >= tail) ? 1 : 0);
    *s += buf;
}
}  // namespace

std::string start_marker(uint64_t ground_ms, uint32_t run, uint64_t offset,
                         bool resync, uint64_t tail, bool proof) {
    char buf[192];
    snprintf(buf, sizeof buf,
             "=== air-log start v=2 ground_ms=%llu run=%08x offset=%llu "
             "resync=%d proof=%d",
             (unsigned long long)ground_ms, run,
             (unsigned long long)offset, resync ? 1 : 0, proof ? 1 : 0);
    std::string s = buf;
    append_tail_lag(&s, tail, offset);
    append_catchup(&s, tail, offset);
    return s + " ===\n";
}
std::string gap_marker(uint64_t ground_ms, uint32_t run, uint64_t expected,
                       uint64_t got, uint64_t dropped, uint64_t tail,
                       bool fsync_loss) {
    char buf[224];
    snprintf(buf, sizeof buf,
             "=== air-log gap v=2 ground_ms=%llu run=%08x expected=%llu "
             "got=%llu dropped=%llu",
             (unsigned long long)ground_ms, run,
             (unsigned long long)expected, (unsigned long long)got,
             (unsigned long long)dropped);
    std::string s = buf;
    append_tail_lag(&s, tail, got);
    append_catchup(&s, tail, got);
    if (fsync_loss) s += " fsync_loss=1";
    return s + " ===\n";
}
std::string receipt_marker(uint64_t ground_ms, uint32_t run, uint64_t offset,
                           uint64_t tail, int proof) {
    char buf[192];
    snprintf(buf, sizeof buf,
             "=== air-log receipt v=2 ground_ms=%llu run=%08x offset=%llu",
             (unsigned long long)ground_ms, run,
             (unsigned long long)offset);
    std::string s = buf;
    append_tail_lag(&s, tail, offset);
    snprintf(buf, sizeof buf, " proof=%d", proof > 0 ? 1 : 0);
    s += buf;
    append_catchup(&s, tail, offset);
    return s + " ===\n";
}
std::string end_marker(uint64_t ground_ms, uint32_t run, const char* reason,
                       uint64_t bytes, uint64_t gaps, uint64_t tail,
                       uint64_t cursor, bool proof) {
    char buf[256];
    snprintf(buf, sizeof buf,
             "=== air-log end v=2 ground_ms=%llu run=%08x offset=%llu",
             (unsigned long long)ground_ms, run,
             (unsigned long long)(cursor == kTailUnknown ? bytes : cursor));
    std::string s = buf;
    append_tail_lag(&s, tail, cursor == kTailUnknown ? bytes : cursor);
    append_catchup(&s, tail, cursor == kTailUnknown ? bytes : cursor);
    snprintf(buf, sizeof buf,
             " reason=%s complete=%d proof=%d bytes=%llu gaps=%llu",
             reason ? reason : "end",
             (tail != kTailUnknown && cursor != kTailUnknown &&
              cursor >= tail)
                 ? 1
                 : 0,
             proof ? 1 : 0, (unsigned long long)bytes,
             (unsigned long long)gaps);
    s += buf;
    if (cursor != kTailUnknown) {
        snprintf(buf, sizeof buf, " cursor=%llu",
                 (unsigned long long)cursor);
        s += buf;
    }
    return s + " ===\n";
}

// ---- Reassembler ----------------------------------------------------

void Reassembler::reset() { *this = Reassembler(); }

bool Reassembler::take_rejected_loud(Rejected* out) {
    if (!rejected_loud_pending_) return false;
    rejected_loud_pending_ = false;
    if (out) *out = rejected_first_;
    return true;
}

bool Reassembler::take_resync_request(uint32_t* run, uint64_t* expected) {
    if (!resync_request_pending_) return false;
    resync_request_pending_ = false;
    if (run) *run = run_;
    if (expected) *expected = expected_;
    return true;
}

std::string Reassembler::reject(const Chunk& chunk) {
    stats_.rejected++;
    rejected_streak_++;
    if (!rejected_loud_done_ && !rejected_loud_pending_) {
        rejected_loud_pending_ = true;
        rejected_loud_done_ = true;
        rejected_first_ = Rejected{chunk.run_id, chunk.offset, chunk.flags,
                                   expected_};
    }
    if (rejected_streak_ >= kRejectedStreakResync) {
        // Wedge recovery (C14/B5): ask for a resync instead of
        // refusing successors forever - cursor enable when a
        // segment is open, legacy catch-up enable (re-anchor)
        // when none is; loud again per trigger.
        rejected_streak_ = 0;
        resync_request_pending_ = true;
        rejected_loud_pending_ = true;
        rejected_first_ = Rejected{chunk.run_id, chunk.offset, chunk.flags,
                                   expected_};
    }
    return std::string();
}

void Reassembler::flush_escape_hold(std::string* out) {
    if (escape_hold_.empty()) return;
    *out += escape_hold_;
    escape_hold_.clear();
}

// Air text out, with marker forgery escaped: a line beginning
// "=== air-log" gets one leading space. A line-start proper
// prefix split across chunks is held until the next text (or a
// marker) decides it, so chunking cannot smuggle a marker.
void Reassembler::emit_text(std::string* out, const std::string& text) {
    if (text.empty()) return;
    stats_.bytes += text.size();
    segment_bytes_ += text.size();  // B6: escape space/inserted
                                    // newline never counted here
    bytes_since_receipt_ += text.size();
    if (bytes_since_receipt_ >= kReceiptBytes) receipt_due_ = true;
    static const std::string kMarkerPrefix = "=== air-log";
    std::string s = escape_hold_ + text;
    const bool held_line_start = !escape_hold_.empty();
    escape_hold_.clear();
    bool at_line_start = last_was_newline_ || held_line_start;
    size_t i = 0;
    while (i < s.size()) {
        if (at_line_start) {
            const size_t nl = s.find('\n', i);
            const size_t line_end = nl == std::string::npos ? s.size() : nl;
            const std::string line = s.substr(i, line_end - i);
            if (nl == std::string::npos && line.size() < kMarkerPrefix.size() &&
                kMarkerPrefix.compare(0, line.size(), line) == 0) {
                escape_hold_ = line;  // undecided; hold for next text
                break;
            }
            if (line.compare(0, kMarkerPrefix.size(), kMarkerPrefix) == 0)
                *out += ' ';
        }
        const size_t nl = s.find('\n', i);
        if (nl == std::string::npos) {
            *out += s.substr(i);
            at_line_start = false;
            break;
        }
        *out += s.substr(i, nl - i + 1);
        i = nl + 1;
        at_line_start = true;
    }
    last_was_newline_ = text.back() == '\n';
}

void Reassembler::emit_marker(std::string* out, const std::string& marker) {
    flush_escape_hold(out);
    if (!last_was_newline_) *out += '\n';
    *out += marker;
    last_was_newline_ = true;
}

void Reassembler::emit_receipt(std::string* out, uint64_t now_ms) {
    emit_marker(out, receipt_marker(now_ms, run_, expected_, tail(),
                                    proof_seen_ ? 1 : 0));
    last_receipt_ms_ = now_ms;
    bytes_since_receipt_ = 0;
    receipt_due_ = false;
}

void Reassembler::maybe_receipt(std::string* out, uint64_t now_ms) {
    if (!have_run_ || !last_was_newline_) return;
    if (receipt_due_ || now_ms - last_receipt_ms_ >= kReceiptMs)
        emit_receipt(out, now_ms);
}

void Reassembler::start_segment(std::string* out, const Chunk& chunk,
                                uint64_t now_ms) {
    have_run_ = true;
    run_ = chunk.run_id;
    expected_ = chunk.offset;
    anchor_offset_ = chunk.offset;
    segment_start_ms_ = now_ms;
    segment_bytes_ = 0;
    segment_gaps_ = 0;
    held_.clear();
    held_bytes_ = 0;
    has_tail_ = chunk.has_tail;
    tail_ = chunk.tail_offset;
    proof_seen_ = chunk.is_liveness();
    emit_marker(out, start_marker(now_ms, run_, expected_,
                                  (chunk.flags & kFlagResyncStart) != 0,
                                  tail(), proof_seen_));
    emit_receipt(out, now_ms);
}

void Reassembler::flush_held(std::string* out, uint64_t now_ms, uint64_t up_to) {
    while (!held_.empty()) {
        auto it = held_.begin();
        if (it->first >= up_to) break;
        const uint64_t offset = it->first;
        std::string text = std::move(it->second.text);
        held_bytes_ -= text.size();
        held_.erase(it);
        if (offset + text.size() <= expected_) {
            stats_.dupe_bytes += text.size();
            continue;
        }
        if (offset > expected_) {
            emit_marker(out, gap_marker(now_ms, run_, expected_, offset,
                                        offset - expected_, tail()));
            stats_.gaps++;
            segment_gaps_++;
            stats_.gap_bytes += offset - expected_;
            expected_ = offset;
            emit_receipt(out, now_ms);
        }
        if (offset < expected_) {
            stats_.dupe_bytes += expected_ - offset;
            text.erase(0, (size_t)(expected_ - offset));
        }
        expected_ += text.size();
        emit_text(out, text);
    }
}

void Reassembler::drain_held(std::string* out, uint64_t now_ms) {
    (void)now_ms;
    while (!held_.empty() && held_.begin()->first <= expected_) {
        auto it = held_.begin();
        const uint64_t offset = it->first;
        std::string text = std::move(it->second.text);
        held_bytes_ -= text.size();
        held_.erase(it);
        if (offset + text.size() <= expected_) {
            stats_.dupe_bytes += text.size();
            continue;
        }
        if (offset < expected_) {
            stats_.dupe_bytes += expected_ - offset;
            text.erase(0, (size_t)(expected_ - offset));
        }
        expected_ += text.size();
        emit_text(out, text);
    }
}

std::string Reassembler::feed(const Chunk& chunk_in, uint64_t now_ms,
                              Accepted* accepted) {
    std::string out;
    stats_.chunks++;
    Chunk chunk = chunk_in;
    chunk.text = sanitize(chunk.text);
    if (chunk.text.size() > kMaxText) chunk.text.resize(kMaxText);
    if (accepted) {
        accepted->kind = AcceptedKind::None;
        accepted->run_id = chunk.run_id;
        accepted->offset = chunk.offset;
        accepted->flags = chunk.flags;
    }
    // B7 verdict issuance: consumed offsets of the last
    // closed segment stay consumed (text/end fully inside
    // them, proof/heartbeat behind their cursor, are None);
    // issued evidence supersedes that record. Called only
    // after the bounds below pass - a rejection is None and
    // leaves the record and the streak logic untouched.
    auto issue = [&](AcceptedKind kind) {
        if (closed_valid_ && chunk.run_id == closed_run_) {
            const uint64_t end = chunk.offset + chunk.text.size();
            const bool consumed =
                kind == AcceptedKind::Proof ||
                        kind == AcceptedKind::Heartbeat
                    ? chunk.offset < closed_expected_
                    : end <= closed_expected_;
            if (consumed) return;
        }
        if (kind != AcceptedKind::End) closed_valid_ = false;
        if (accepted) accepted->kind = kind;
    };

    const bool new_run = !have_run_ || chunk.run_id != run_;
    const bool rotation_reset = have_run_ && !new_run &&
                                (chunk.flags & kFlagRotation) &&
                                chunk.offset < expected_;
    const bool resync_rewind = have_run_ && !new_run && !rotation_reset &&
                               (chunk.flags & kFlagResyncStart) &&
                               chunk.offset < expected_ &&
                               expected_ - chunk.offset > kCatchupBound;
    const bool new_segment = new_run || rotation_reset || resync_rewind;

    // Segment-size plausibility (B5): the declared tail may
    // not exceed anchor + pair (<=2 MiB) + catchup + log
    // production over the segment's age. An absurd tail buys
    // no backlog credit; on a sane-offset chunk the tail
    // declaration is ignored rather than trusted.
    const uint64_t age_ms =
        (!new_segment && now_ms > segment_start_ms_)
            ? now_ms - segment_start_ms_
            : 0;
    const uint64_t production =
        std::min<uint64_t>(age_ms / 1000 * kProductionBytesPerSec +
                               age_ms % 1000 * kProductionBytesPerSec / 1000,
                           1ull << 40);
    const uint64_t plausible_span =
        kPairBound + kCatchupBound + production;
    const uint64_t plausible_tail_max =
        (new_segment ? chunk.offset : anchor_offset_) + plausible_span;
    const bool tail_declared = chunk.has_tail;
    if (chunk.has_tail && chunk.tail_offset > plausible_tail_max)
        chunk.has_tail = false;  // absurd tail: ignored (B5)

    // Bounds BEFORE any segment switch. kMaxOffset absolute; a
    // chunk starting past its own declared tail is not log
    // text; a new segment's start offset is plausibility-
    // bounded (offset=tail=2^39 refused, streak resyncs).
    // Flagged jumps: catchup + backlog credit capped by the
    // plausible tail (non-vacuous, B5); v1 (no tail anywhere)
    // keeps the legacy kMaxAhead+catchup bound. Plain jumps
    // keep kMaxAhead (streak resync recovers a lost flag).
    if (chunk.offset > kMaxOffset ||
        (tail_declared && chunk.offset > chunk_in.tail_offset) ||
        (new_segment && chunk.offset > kMaxSegmentStartOffset))
        return reject(chunk);
    if (!new_segment && chunk.offset > expected_) {
        const uint64_t jump = chunk.offset - expected_;
        const bool flagged =
            (chunk.flags & (kFlagResyncStart | kFlagGap | kFlagEnd)) != 0;
        uint64_t bound = kMaxAhead;
        if (flagged && (tail_declared || has_tail_)) {
            const uint64_t declared_tail =
                tail_declared ? chunk_in.tail_offset : tail_;
            const uint64_t declared_backlog =
                declared_tail > expected_ ? declared_tail - expected_ : 0;
            const uint64_t plausible_backlog =
                plausible_tail_max > expected_
                    ? plausible_tail_max - expected_
                    : 0;
            bound = kCatchupBound +
                    std::min(declared_backlog, plausible_backlog);
        } else if (flagged) {
            bound = kMaxAhead + kCatchupBound;  // v1, no tail
        }
        if (jump > bound) return reject(chunk);
    }
    rejected_streak_ = 0;  // accepted chunk breaks the streak
    if (chunk.is_proof()) stats_.proof_chunks++;
    if (chunk.is_heartbeat()) stats_.heartbeat_chunks++;

    bool just_started = false;
    bool proof_transition = false;
    if (new_segment) {
        if (have_run_) {
            // Close the prior segment with its own end marker
            // (per-segment bytes/gaps, B6) before the new start.
            flush_held(&out, now_ms, UINT64_MAX);
            emit_marker(&out,
                        end_marker(now_ms, run_,
                                   new_run ? "new_run"
                                           : rotation_reset ? "rotation"
                                                            : "resync_rewind",
                                   segment_bytes_, segment_gaps_, tail(),
                                   expected_, proof_seen_));
        }
        start_segment(&out, chunk, now_ms);
        just_started = true;
    } else {
        if (chunk.has_tail) {
            has_tail_ = true;
            tail_ = std::max(tail_, chunk.tail_offset);
        }
        if (chunk.is_liveness() && !proof_seen_) {
            proof_seen_ = true;
            proof_transition = true;  // receipt records it (B1)
        }
    }
    // First proof/heartbeat of a segment lands a receipt
    // (deferred to a line boundary like any receipt).
    auto proof_receipt = [&] {
        if (!proof_transition) return;
        proof_transition = false;
        if (last_was_newline_) emit_receipt(&out, now_ms);
        else receipt_due_ = true;
    };

    bool gap_marked = false;
    if (chunk.offset > expected_ &&
        (chunk.flags & (kFlagGap | kFlagResyncStart | kFlagEnd))) {
        flush_held(&out, now_ms, chunk.offset);
        if (expected_ < chunk.offset) {
            emit_marker(&out, gap_marker(now_ms, run_, expected_,
                                         chunk.offset,
                                         chunk.offset - expected_, tail()));
            stats_.gaps++;
            segment_gaps_++;
            stats_.gap_bytes += chunk.offset - expected_;
            expected_ = chunk.offset;
            emit_receipt(&out, now_ms);
            proof_transition = false;  // that receipt carries it
            gap_marked = true;
        }
    }
    if (!gap_marked && chunk.offset == expected_ &&
        (chunk.flags & kFlagGap)) {
        // dropped_before is a declaration like the tail: cap
        // the accounting at segment plausibility (B5).
        const uint64_t dropped =
            std::min<uint64_t>(chunk.dropped_before, plausible_span);
        emit_marker(&out, gap_marker(now_ms, run_, expected_, chunk.offset,
                                     dropped, tail()));
        stats_.gaps++;
        segment_gaps_++;
        stats_.gap_bytes += dropped;
        emit_receipt(&out, now_ms);
        proof_transition = false;
        gap_marked = true;
    }

    if (chunk.offset > expected_) {
        if (held_.count(chunk.offset)) {
            stats_.dupe_bytes += chunk.text.size();
            proof_receipt();
            return out;
        }
        if (held_.size() >= kMaxHeldChunks ||
            held_bytes_ + chunk.text.size() > kMaxHeldBytes) {
            flush_held(&out, now_ms, UINT64_MAX);
        }
        if (chunk.offset > expected_) {
            if (!chunk.text.empty()) {
                held_[chunk.offset] = Held{chunk.text, now_ms};
                held_bytes_ += chunk.text.size();
                issue(AcceptedKind::Text);  // new held text (B7)
            }
            // Zero-text ahead of the cursor (proof/heartbeat
            // included) is not at-cursor liveness: None (B7).
            proof_receipt();
            return out;
        }
    }

    // B7 disposition at the cursor, before emission moves it:
    // End at/ahead or carrying new text, new text (partial
    // overlap suffix counts), zero-text proof/heartbeat
    // exactly at the cursor. Everything else - fully
    // consumed duplicate, stale proof/heartbeat/end behind
    // the cursor, zero-text resync/gap - is None.
    {
        const bool new_text = !chunk.text.empty() &&
                              chunk.offset + chunk.text.size() > expected_;
        if (chunk.flags & kFlagEnd) {
            if (new_text || chunk.offset >= expected_)
                issue(AcceptedKind::End);
        } else if (new_text) {
            issue(AcceptedKind::Text);
        } else if (chunk.text.empty() && chunk.offset == expected_ &&
                   chunk.is_heartbeat()) {
            issue(AcceptedKind::Heartbeat);
        } else if (chunk.text.empty() && chunk.offset == expected_ &&
                   chunk.is_proof()) {
            issue(AcceptedKind::Proof);
        }
    }

    if (chunk.offset + chunk.text.size() <= expected_) {
        stats_.dupe_bytes += chunk.text.size();
    } else {
        std::string text = chunk.text;
        if (chunk.offset < expected_) {
            stats_.dupe_bytes += expected_ - chunk.offset;
            text.erase(0, (size_t)(expected_ - chunk.offset));
        }
        expected_ += text.size();
        emit_text(&out, text);
        drain_held(&out, now_ms);
    }

    if ((chunk.flags & kFlagResyncStart) && !just_started) {
        emit_receipt(&out, now_ms);
        proof_transition = false;
    }
    proof_receipt();
    maybe_receipt(&out, now_ms);

    if (chunk.flags & kFlagEnd) {
        flush_held(&out, now_ms, UINT64_MAX);
        emit_marker(&out, end_marker(now_ms, run_, "air_end",
                                     segment_bytes_, segment_gaps_,
                                     tail(), expected_, proof_seen_));
        // B7: this run's consumed offsets stay consumed
        // across the close (never regress the record).
        if (!closed_valid_ || closed_run_ != run_ ||
            expected_ > closed_expected_) {
            closed_valid_ = true;
            closed_run_ = run_;
            closed_expected_ = expected_;
        }
        have_run_ = false;
        held_.clear();
        held_bytes_ = 0;
    }
    return out;
}

std::string Reassembler::tick(uint64_t now_ms) {
    std::string out;
    if (!held_.empty()) {
        uint64_t oldest = UINT64_MAX;
        for (const auto& e : held_) oldest = std::min(oldest, e.second.since_ms);
        if (now_ms >= oldest && now_ms - oldest >= kGapFlushMs)
            flush_held(&out, now_ms, UINT64_MAX);
    }
    maybe_receipt(&out, now_ms);
    return out;
}

void Reassembler::note_external_gap() {
    if (!have_run_) return;
    stats_.gaps++;
    segment_gaps_++;
}

std::string Reassembler::finish(uint64_t now_ms, const char* reason) {
    std::string out;
    if (!have_run_) return out;  // no duplicate end marker (B6)
    flush_held(&out, now_ms, UINT64_MAX);
    emit_marker(&out, end_marker(now_ms, run_, reason, segment_bytes_,
                                 segment_gaps_, tail(), expected_,
                                 proof_seen_));
    if (!closed_valid_ || closed_run_ != run_ ||
        expected_ > closed_expected_) {
        closed_valid_ = true;  // B7, as on air_end
        closed_run_ = run_;
        closed_expected_ = expected_;
    }
    have_run_ = false;
    held_.clear();
    held_bytes_ = 0;
    return out;
}

// ---- Gate -----------------------------------------------------------

Gate::ChunkKind gate_kind(AcceptedKind kind) {
    switch (kind) {
        case AcceptedKind::Text: return Gate::ChunkKind::Text;
        case AcceptedKind::Proof: return Gate::ChunkKind::Proof;
        case AcceptedKind::Heartbeat:
            return Gate::ChunkKind::Heartbeat;
        case AcceptedKind::End: return Gate::ChunkKind::End;
        case AcceptedKind::None: return Gate::ChunkKind::Other;
    }
    return Gate::ChunkKind::Other;
}

void Gate::set_capability(Cap cap, bool has_run) {
    if (cap == Cap::Incapable) {
        // Chunk evidence outranks a stale incapable record: if
        // chunks proved the streamer exists, an info without
        // logstream does not un-prove it (C17). Only a fresh
        // incapable with no chunk evidence clears commanding.
        if (!last_live_valid_) {
            commanded_ = false;
            running_ = false;
            disable_owed_ = false;
            resend_pending_ = false;
            silence_accum_ms_ = 0;
            silence_counting_ = false;
            loud_not_before_ms_ = 0;
            end_reset_done_ = false;
        } else {
            cap = Cap::Capable;
        }
    } else if (cap == Cap::Capable && cap_ != Cap::Capable) {
        if (commanded_) {
            resend_pending_ = true;
            grace_eligible_ = true;
        }
        disable_probe_pending_ = true;
        loud_uncommanded_done_ = false;
    }
    cap_ = cap;
    cap_has_run_ = has_run;
}

void Gate::air_run_changed() {
    loud_no_cap_done_ = false;
    loud_uncommanded_done_ = false;
    disable_probe_pending_ = true;
    last_live_valid_ = false;
    end_reset_done_ = false;
    if (commanded_) {
        resend_pending_ = true;
        running_ = false;
        // New air run: banked silence is not forgiven silently,
        // but the resend gets its answer grace (B4) from the
        // next tick, so no false loud before the air can reply.
        grace_pending_ = true;
        grace_eligible_ = true;
    }
}

void Gate::request_resync() {
    if (commanded_) {
        resend_pending_ = true;
        grace_pending_ = true;  // answer grace from next tick (B4)
        grace_eligible_ = true;
    }
}

// Silence accounting (B4), called from tick with the current
// link state. The clock counts only commanded+linked+
// sidecar-ok+debug-on time since the last liveness/enable:
// transitions out of counting bank the elapsed interval and
// pause (flap duration excluded, never backdated on relink,
// so no false loud on the relink tick), transitions in
// resume from the banked total. Loud additionally defers to
// loud_not_before_ms_ (the resend answer grace).
void Gate::note_silence(uint64_t now_ms, bool linked, Actions* a) {
    const bool live = last_live_valid_ &&
                      now_ms >= last_live_ms_ &&
                      now_ms - last_live_ms_ <= kSilenceLoudMs;
    if (running_ && !live) {
        running_ = false;
        a->running_expired = true;
    }
    const bool counting =
        commanded_ && linked && sidecar_ok_ && debug_on_;
    if (counting && !silence_counting_) {
        silence_counting_ = true;
        silence_since_ms_ = now_ms;  // resume, never backdate (B4)
    } else if (!counting && silence_counting_) {
        silence_counting_ = false;
        if (now_ms > silence_since_ms_)
            silence_accum_ms_ += now_ms - silence_since_ms_;
    }
    if (counting) {
        const uint64_t total = silence_accum_ms_ +
                               (now_ms > silence_since_ms_
                                    ? now_ms - silence_since_ms_
                                    : 0);
        if (total >= kSilenceLoudMs && now_ms >= loud_not_before_ms_ &&
            !loud_not_running_done_) {
            a->loud_not_running = true;
            loud_not_running_done_ = true;
            grace_used_ = false;
            next_enable_retry_ms_ = now_ms + kEnableRetryMs;
        }
    }
}

Gate::Actions Gate::on_chunk(uint64_t now_ms, ChunkKind kind,
                             bool sidecar_ok) {
    Actions a;
    linked_ = true;
    sidecar_ok_ = sidecar_ok;
    // Chunk evidence updates capability (C17): a KA_MSG_LOG
    // chunk proves the streamer exists whatever info said.
    if (cap_ != Cap::Capable) {
        cap_ = Cap::Capable;
        cap_has_run_ = true;
        disable_probe_pending_ = true;
    }
    if (commanded_) {
        if (kind == ChunkKind::Text || kind == ChunkKind::Proof ||
            kind == ChunkKind::Heartbeat) {
            // Liveness (B1/B7): accepted text, PROOF and
            // HEARTBEAT all refresh it and clear banked
            // silence - an idle stream heartbeating is alive.
            // Only accepted text sets RUNNING / running_proof
            // (and only while the sidecar writes).
            const bool was_running = running_;
            last_live_ms_ = now_ms;
            last_live_valid_ = true;
            end_reset_done_ = false;
            silence_accum_ms_ = 0;
            if (silence_counting_) silence_since_ms_ = now_ms;
            loud_not_running_done_ = false;
            loud_not_before_ms_ = 0;
            grace_pending_ = false;
            grace_eligible_ = false;
            grace_used_ = false;
            if (kind == ChunkKind::Text && sidecar_ok) {
                running_ = true;
                if (!was_running) a.running_proof = true;
            } else if (kind == ChunkKind::Text) {
                running_ = false;
            }
        } else if (kind == ChunkKind::End) {
            // Commanded but ended (accepted end only, B7):
            // silence counts from the end chunk, not from
            // before it - once per liveness episode, so
            // repeated ends cannot keep clearing banked
            // silence and deferring the loud forever.
            running_ = false;
            last_live_valid_ = false;
            if (!end_reset_done_) {
                end_reset_done_ = true;
                silence_accum_ms_ = 0;
                if (silence_counting_) silence_since_ms_ = now_ms;
                loud_not_running_done_ = false;
                loud_not_before_ms_ = 0;
            }
        }
        return a;
    }
    if (disable_sent_valid_ && now_ms >= disable_sent_ms_ &&
        now_ms - disable_sent_ms_ <= kDisableGraceMs)
        return a;
    if (!loud_uncommanded_done_) {
        a.loud_uncommanded = true;
        loud_uncommanded_done_ = true;
    }
    // Disable attempt at a bounded rate, capability record or
    // not: the chunk proved a streamer exists (C17).
    if (now_ms >= next_uncommanded_disable_ms_ &&
        now_ms >= next_send_ms_) {
        a.send = 0;
        probe_in_flight_ = true;
        disable_probe_pending_ = false;
        disable_sent_ms_ = now_ms;
        disable_sent_valid_ = true;
        next_uncommanded_disable_ms_ =
            now_ms + kUncommandedDisableRetryMs;
    }
    return a;
}

Gate::Actions Gate::tick(uint64_t now_ms, bool debug_on, bool linked,
                         bool sidecar_ok) {
    Actions a;
    debug_on_ = debug_on;
    sidecar_ok_ = sidecar_ok;
    if (grace_pending_ && linked) {  // unlinked time burns no grace
        grace_pending_ = false;
        if (!grace_used_) {
            grace_used_ = true;
            loud_not_before_ms_ = std::max(
                loud_not_before_ms_, now_ms + kEnableAnswerGraceMs);
        }
    }
    if (linked && !linked_) {
        if (commanded_) {
            resend_pending_ = true;
            grace_eligible_ = true;
            // No false loud on the relink tick (B4): the resend
            // below gets its answer grace even if the send
            // itself is deferred by the send backoff. Once per
            // silence episode: rapid flapping cannot defer a
            // due loud forever.
            if (!grace_used_) {
                grace_used_ = true;
                loud_not_before_ms_ = std::max(
                    loud_not_before_ms_, now_ms + kEnableAnswerGraceMs);
            }
        }
        disable_probe_pending_ = true;
        loud_uncommanded_done_ = false;
        if (!cap_has_run_) loud_no_cap_done_ = false;
    }
    if (!linked && linked_) {
        if (commanded_ || running_) a.stats_line = true;
        running_ = false;
        resend_pending_ = commanded_;
        // loud_not_running_done_ and banked silence persist
        // across the flap: flapping cannot evade loud (C8).
    }
    linked_ = linked;

    if (!debug_on && commanded_) disable_owed_ = true;
    if (debug_on) {
        disable_owed_ = false;
        disable_probe_pending_ = false;
    } else {
        silence_accum_ms_ = 0;
        silence_counting_ = false;
        loud_not_running_done_ = false;
        loud_not_before_ms_ = 0;
        grace_pending_ = false;
        grace_eligible_ = false;
        grace_used_ = false;
        loud_sidecar_done_ = false;
        end_reset_done_ = false;
    }

    // Sidecar feedback (C11): Debug on, sidecar not writing -
    // do not command; disable a commanded stream; loud on the
    // transition; resume below when writing returns.
    const bool sidecar_blocked = debug_on && linked &&
                                 cap_ == Cap::Capable && !sidecar_ok;
    if (sidecar_blocked) {
        if (!loud_sidecar_done_) {
            a.loud_sidecar = true;
            loud_sidecar_done_ = true;
        }
        if (commanded_ && now_ms >= next_send_ms_) {
            a.send = 0;
            commanded_ = false;
            running_ = false;
            probe_in_flight_ = false;
            disable_sent_ms_ = now_ms;
            disable_sent_valid_ = true;
            a.stats_line = true;
        }
        note_silence(now_ms, linked, &a);
        return a;
    }
    if (sidecar_ok) loud_sidecar_done_ = false;

    const bool want = debug_on && linked && cap_ == Cap::Capable &&
                      sidecar_ok;
    // Enable retry after loud, bounded rate (C8): a lost enable
    // is re-sent, never loud-once-and-quiet forever.
    const bool retry_due = commanded_ && loud_not_running_done_ &&
                           !running_ && now_ms >= next_enable_retry_ms_;
    if (want && (!commanded_ || resend_pending_ || retry_due) &&
        now_ms >= next_send_ms_) {
        a.send = 1;
        if (!commanded_) {
            silence_accum_ms_ = 0;
            silence_counting_ = false;
            last_live_valid_ = false;
            loud_not_running_done_ = false;
            end_reset_done_ = false;
        }
        commanded_ = true;
        // A first enable or an eligible resend (relink/resync/
        // capability) arms the answer grace, once per silence
        // episode (B4). A send-failure retry does not: loud
        // must still fire while sends keep failing.
        const uint64_t silence_total =
            silence_accum_ms_ +
            (silence_counting_ && now_ms > silence_since_ms_
                 ? now_ms - silence_since_ms_
                 : 0);
        if ((!grace_used_ && grace_eligible_) ||
            silence_total < kSilenceLoudMs) {
            if (grace_eligible_) grace_used_ = true;
            loud_not_before_ms_ = std::max(
                loud_not_before_ms_, now_ms + kEnableAnswerGraceMs);
        }
        grace_eligible_ = false;
        if (retry_due) next_enable_retry_ms_ = now_ms + kEnableRetryMs;
        resend_pending_ = false;
        loud_uncommanded_done_ = false;
        probe_in_flight_ = false;
    } else if (disable_owed_ && linked && cap_ == Cap::Capable &&
               now_ms >= next_send_ms_) {
        a.send = 0;
        commanded_ = false;
        running_ = false;
        disable_owed_ = false;
        probe_in_flight_ = false;
        disable_sent_ms_ = now_ms;
        disable_sent_valid_ = true;
        a.stats_line = true;
    } else if (!debug_on && !commanded_ && disable_probe_pending_ &&
               linked && cap_ == Cap::Capable &&
               now_ms >= next_send_ms_) {
        a.send = 0;
        disable_probe_pending_ = false;
        probe_in_flight_ = true;
        disable_sent_ms_ = now_ms;
        disable_sent_valid_ = true;
    }

    if (debug_on && linked && cap_ == Cap::Incapable && !loud_no_cap_done_) {
        a.loud_no_capability = true;
        loud_no_cap_done_ = true;
    }
    note_silence(now_ms, linked, &a);
    return a;
}

void Gate::send_failed(uint64_t now_ms, int value) {
    next_send_ms_ = now_ms + kSendRetryMs;
    if (value == 1) {
        // Commanded stays set (C8): the failure reaches the
        // commanded!=running loud, and the enable retries after
        // the backoff via resend_pending.
        resend_pending_ = true;
    } else if (value == 0 && probe_in_flight_) {
        probe_in_flight_ = false;
        disable_probe_pending_ = true;
        disable_sent_valid_ = false;
    } else if (value == 0) {
        commanded_ = true;
        disable_owed_ = true;
        disable_sent_valid_ = false;
    }
}

// ---- Writer ---------------------------------------------------------
// Lock discipline as run110: intake_mu_ brief, never across
// feed/write/fsync; writer_mu_ across card I/O, radio never
// waits for it. Order writer -> intake/snapshot, each brief.

Writer::Writer(PathFn sd_path, EnabledFn enabled, bool autostart)
    : sd_path_fn_(std::move(sd_path)), enabled_fn_(std::move(enabled)),
      autostart_(autostart) {}

Writer::~Writer() {
    stop_ = true;
    if (thread_) {
        auto* t = (std::thread*)thread_;
        t->join();
        delete t;
    }
    if (fd_ >= 0) close(fd_);
}

void Writer::start() {
    if (thread_started_.exchange(true)) return;
    thread_ = new std::thread([this] { thread_main(); });
}

void Writer::thread_main() {
    pthread_setname_np(pthread_self(), "air-log-write");
    sched_param sp{};
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    while (!stop_) {
        tick(steady_ms());
        std::this_thread::sleep_for(std::chrono::milliseconds(kTickMs));
    }
}

void Writer::submit(const Chunk& chunk) {
    if (autostart_) start();
    std::lock_guard<std::mutex> lk(intake_mu_);
    if (queue_stats_stale_ && enabled_fn_()) {
        queue_stats_ = Stats();
        queue_stats_stale_ = false;
    }
    const size_t size = chunk.text.size() + kChunkHeader;
    while (!queue_.empty() && queued_bytes_ + size > kMaxQueuedBytes) {
        const Chunk& old = queue_.front();
        queue_stats_.queue_dropped_chunks++;
        queue_stats_.queue_dropped_bytes += old.text.size();
        queued_bytes_ -= old.text.size() + kChunkHeader;
        queue_.pop_front();
    }
    if (queued_bytes_ + size > kMaxQueuedBytes) {
        queue_stats_.queue_dropped_chunks++;
        queue_stats_.queue_dropped_bytes += chunk.text.size();
        return;
    }
    queue_.push_back(chunk);
    queued_bytes_ += size;
}

size_t Writer::queue_size() {
    std::lock_guard<std::mutex> lk(intake_mu_);
    return queue_.size();
}

void Writer::add_queue_drops(uint64_t chunks, uint64_t bytes) {
    if (!chunks && !bytes) return;
    std::lock_guard<std::mutex> lk(intake_mu_);
    queue_stats_.queue_dropped_chunks += chunks;
    queue_stats_.queue_dropped_bytes += bytes;
}

void Writer::drop_queue() {
    std::deque<Chunk> dead;
    {
        std::lock_guard<std::mutex> lk(intake_mu_);
        dead.swap(queue_);
        queued_bytes_ = 0;
    }
    uint64_t bytes = 0;
    for (const Chunk& c : dead) bytes += c.text.size();
    add_queue_drops(dead.size(), bytes);
}

void Writer::publish_locked() {
    Stats s;
    bool active;
    std::string sidecar;
    if (session_active_) {
        s = reassembler_.stats();
        active = true;
        sidecar = fd_ >= 0 ? sidecar_ : std::string();
    } else {
        s = last_stats_;
        active = false;
    }
    {
        std::lock_guard<std::mutex> lk(snapshot_mu_);
        snapshot_stats_ = s;
        snapshot_session_active_ = active;
        snapshot_sidecar_ = sidecar;
        snapshot_cursor_valid_ =
            session_active_ && reassembler_.segment_open();
        snapshot_run_ = reassembler_.run_id();
        snapshot_expected_ = reassembler_.expected();
    }
    writing_ = fd_ >= 0 && !capped_;
    capped_atomic_ = capped_;
    faulted_atomic_ =
        capped_ || open_failed_loud_ || write_failed_loud_;
}

void Writer::begin_locked() {
    session_active_ = true;
    session_sd_path_.clear();
    reassembler_.reset();
    {
        std::lock_guard<std::mutex> lk(intake_mu_);
        if (queue_stats_stale_) {
            queue_stats_ = Stats();
            queue_stats_stale_ = false;
        }
    }
    session_written_ = 0;
    capped_ = false;
    open_failed_loud_ = false;
    write_failed_loud_ = false;
    reopen_gap_pending_ = false;
    pending_.clear();
    clear_accepted();  // stale evidence never crosses sessions (B7)
    publish_locked();
}

bool Writer::try_open_locked(const std::string& sd_path, uint64_t now_ms) {
    const std::string path = sidecar_path(sd_path);
    const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC,
                        0644);
    if (fd < 0) {
        if (!open_failed_loud_) {
            open_failed_loud_ = true;
            printf("air-log: WARNING cannot open sidecar %s: %s - AIR LOG "
                   "NOT WRITING, retrying (check card space/mount)\n",
                   path.c_str(), strerror(errno));
        }
        publish_locked();
        return false;
    }
    fd_ = fd;
    sidecar_ = path;
    session_sd_path_ = sd_path;
    open_failed_loud_ = false;
    write_failed_loud_ = false;
    printf("air-log: sidecar writing %s\n", path.c_str());
    if (reopen_gap_pending_ && !reassembler_.segment_open()) {
        reopen_gap_pending_ = false;  // no segment to mark (B6)
    }
    if (reopen_gap_pending_) {
        // C20: bytes written before the fsync failure may not
        // have persisted. Mark the loss at the reopen point
        // before any new text, never a clean concatenation.
        reopen_gap_pending_ = false;
        const std::string marker =
            "\n" + gap_marker(now_ms, reassembler_.run_id(),
                              reassembler_.expected(),
                              reassembler_.expected(), 0,
                              reassembler_.tail(), true);
        if (!write_locked(marker)) {
            reopen_gap_pending_ = true;  // marker itself failed; retry
            publish_locked();
            return false;
        }
        reassembler_.note_external_gap();  // counts in gaps= (B6)
    }
    publish_locked();
    return true;
}

bool Writer::write_locked(const std::string& text) {
    if (write_hook_) write_hook_();
    size_t written = 0;
    if (!write_all(fd_, text, &written)) {
        if (!write_failed_loud_) {
            write_failed_loud_ = true;
            printf("air-log: WARNING sidecar write failed (%s) - AIR LOG "
                   "NOT WRITING, closing and retrying, check card "
                   "space/mount\n",
                   strerror(errno));
        }
        close(fd_);
        fd_ = -1;
        pending_ = text.substr(written) + pending_;
        publish_locked();
        return false;
    }
    session_written_ += written;
    return true;
}

// fsync with failure marking (C20): a failed fsync means the
// written tail may be lost on power cut; close, fault, and let
// the reopen write the fsync_loss gap marker.
bool Writer::sync_locked() {
    if (fd_ < 0) return false;
    if (write_hook_) write_hook_();
    const bool forced = fail_next_fsync_.exchange(false);
    if (forced || fsync(fd_) != 0) {
        if (!write_failed_loud_) {
            write_failed_loud_ = true;
            printf("air-log: WARNING sidecar fsync failed (%s) - AIR LOG "
                   "NOT WRITING, closing and retrying; reopen marks "
                   "the possible loss with a gap marker\n",
                   forced ? "forced (test)" : strerror(errno));
        }
        close(fd_);
        fd_ = -1;
        reopen_gap_pending_ = true;
        publish_locked();
        return false;
    }
    return true;
}

void Writer::note_rejected_locked() {
    Reassembler::Rejected r;
    if (reassembler_.take_rejected_loud(&r))
        printf("air-log: WARNING chunk rejected (run=%08x offset=%llu "
               "flags=0x%02x, stream expected=%llu) - that air evidence "
               "never reached the sidecar; further rejections counted "
               "as rejected= on the stats/close lines\n",
               r.run_id, (unsigned long long)r.offset, r.flags,
               (unsigned long long)r.expected);
    uint32_t run;
    uint64_t expected;
    if (reassembler_.take_resync_request(&run, &expected)) {
        printf("air-log: WARNING rejected-chunk streak - requesting "
               "cursor resync (run=%08x expected=%llu) instead of "
               "refusing successors behind a lost flag chunk\n",
               run, (unsigned long long)expected);
        std::lock_guard<std::mutex> lk(snapshot_mu_);
        snapshot_resync_pending_ = true;
        snapshot_resync_run_ = run;
        snapshot_resync_expected_ = expected;
    }
}

// Accepted-evidence feedback (B7). Called on the writer
// thread as each chunk is fed, before the batch's card
// write/fsync: the snapshot lock is brief and never held
// across I/O, so the radio poll cannot wait on the card.
void Writer::record_accepted(const Accepted& accepted) {
    if (accepted.kind == AcceptedKind::None) return;
    AcceptedEvidence e;
    e.kind = gate_kind(accepted.kind);
    e.run_id = accepted.run_id;
    e.offset = accepted.offset;
    e.flags = accepted.flags;
    std::lock_guard<std::mutex> lk(snapshot_mu_);
    // Consecutive same-kind coalesces to the first entry:
    // a text burst is one RUNNING proof (first chunk named),
    // repeated heartbeats one liveness refresh at poll time.
    // Kind transitions (Text->End->Text) are all kept.
    if (!accepted_.empty() && accepted_.back().kind == e.kind)
        return;
    while (accepted_.size() >= kMaxAcceptedFeedback)
        accepted_.pop_front();  // bounded; latest survives
    accepted_.push_back(e);
}

void Writer::clear_accepted() {
    std::lock_guard<std::mutex> lk(snapshot_mu_);
    accepted_.clear();
}

bool Writer::take_accepted(AcceptedEvidence* out) {
    std::lock_guard<std::mutex> lk(snapshot_mu_);
    if (accepted_.empty()) return false;
    if (out) *out = accepted_.front();
    accepted_.pop_front();
    return true;
}

void Writer::close_locked(const char* reason, uint64_t now_ms,
                          bool keep_queue) {
    if (!session_active_) return;
    note_rejected_locked();
    if (!keep_queue) drop_queue();
    if (fd_ >= 0) {
        std::string out = pending_;
        pending_.clear();
        out += reassembler_.finish(now_ms, reason);
        if (write_hook_) write_hook_();
        size_t written = 0;
        if (!write_all(fd_, out, &written))
            printf("air-log: WARNING sidecar write failed (%s) on close - "
                   "sidecar truncated, check card space/mount\n",
                   strerror(errno));
        else
            session_written_ += written;
        if (!sync_locked())
            printf("air-log: WARNING sidecar fsync failed on close (%s) - "
                   "tail may be lost, check card space/mount\n", reason);
        if (fd_ >= 0) close(fd_);
        fd_ = -1;
    } else {
        pending_.clear();
        (void)reassembler_.finish(now_ms, reason);
    }
    last_stats_ = reassembler_.stats();
    {
        std::lock_guard<std::mutex> lk(intake_mu_);
        last_stats_.queue_dropped_chunks =
            queue_stats_.queue_dropped_chunks;
        last_stats_.queue_dropped_bytes = queue_stats_.queue_dropped_bytes;
        queue_stats_stale_ = true;
    }
    printf("air-log: sidecar closed (%s) %s bytes=%llu gaps=%llu "
           "gap_bytes=%llu dupes=%llu queue_dropped=%llu/%llu "
           "rejected=%llu proof=%llu heartbeat=%llu\n",
           reason, sidecar_.empty() ? "(never opened)" : sidecar_.c_str(),
           (unsigned long long)last_stats_.bytes,
           (unsigned long long)last_stats_.gaps,
           (unsigned long long)last_stats_.gap_bytes,
           (unsigned long long)last_stats_.dupe_bytes,
           (unsigned long long)last_stats_.queue_dropped_chunks,
           (unsigned long long)last_stats_.queue_dropped_bytes,
           (unsigned long long)last_stats_.rejected,
           (unsigned long long)last_stats_.proof_chunks,
           (unsigned long long)last_stats_.heartbeat_chunks);
    session_active_ = false;
    sidecar_.clear();
    session_sd_path_.clear();
    reopen_gap_pending_ = false;
    open_failed_loud_ = false;   // fault clears with the session;
    write_failed_loud_ = false;  // capped_ persists until begin
    clear_accepted();  // B7: live-session evidence only
    publish_locked();
}

void Writer::tick(uint64_t now_ms) {
    std::lock_guard<std::mutex> lk(writer_mu_);
    const bool enabled = enabled_fn_();
    if (!enabled) {
        if (session_active_) close_locked("debug_off", now_ms);
        capped_ = false;  // cap is per Debug session; clearing it
                          // here lets the gate re-enable next ON
        drop_queue();
        publish_locked();
        return;
    }
    if (!session_active_ && queue_size()) begin_locked();
    if (!session_active_) return;

    const std::string sd = sd_path_fn_();
    if (!session_sd_path_.empty() && sd != session_sd_path_)
        close_locked("rotate", now_ms, true);
    if (!session_active_) {
        if (queue_size()) begin_locked();
        else return;
    }
    if (capped_) {
        drop_queue();
        publish_locked();
        return;
    }
    if (fd_ < 0) {
        if (sd.empty()) {
            if (!open_failed_loud_) {
                open_failed_loud_ = true;
                printf("air-log: WARNING SD log not writing - air sidecar "
                       "waiting for the card (chunks held, bounded)\n");
            }
            publish_locked();
            return;
        }
        if (!try_open_locked(sd, now_ms)) {
            publish_locked();
            return;
        }
    }

    std::string out;
    bool cap_hit = false;
    if (pending_.empty()) {
        std::deque<Chunk> batch;
        {
            std::lock_guard<std::mutex> ilk(intake_mu_);
            batch.swap(queue_);
            queued_bytes_ = 0;
        }
        while (!batch.empty() && out.size() <= 64 * 1024) {
            // Cap reserve (B6): stop feeding before the cap so
            // the closing emission fits whole; never truncate
            // pending mid-emission (bytes= stays coherent).
            const uint64_t total =
                session_written_ + pending_.size() + out.size();
            if (total > 0 && total + kCapReserveBytes > kMaxSessionBytes) {
                cap_hit = true;
                break;
            }
            Chunk chunk = batch.front();
            batch.pop_front();
            Accepted accepted;
            out += reassembler_.feed(chunk, now_ms, &accepted);
            record_accepted(accepted);  // B7, pre-write
        }
        note_rejected_locked();
        if (!cap_hit) out += reassembler_.tick(now_ms);
        if (!batch.empty()) {
            std::lock_guard<std::mutex> ilk(intake_mu_);
            while (!batch.empty()) {
                const Chunk& c = batch.back();
                const size_t size = c.text.size() + kChunkHeader;
                if (queued_bytes_ + size > kMaxQueuedBytes) {
                    queue_stats_.queue_dropped_chunks++;
                    queue_stats_.queue_dropped_bytes += c.text.size();
                } else {
                    queue_.push_front(c);
                    queued_bytes_ += size;
                }
                batch.pop_back();
            }
        }
    }
    if (!out.empty()) pending_ += out;
    publish_locked();

    if (!pending_.empty()) {
        const std::string batch = pending_;
        pending_.clear();
        if (!write_locked(batch)) {
            publish_locked();
            return;
        }
    }
    if (cap_hit && fd_ >= 0) {
        // Anchored own line via finish/emit_marker even after
        // a partial air line (B6); no marker if air_end
        // already closed the segment.
        const std::string end = reassembler_.finish(now_ms, "cap");
        if (!end.empty()) (void)write_locked(end);
        (void)sync_locked();
        if (fd_ >= 0) close(fd_);
        fd_ = -1;
        capped_ = true;
        printf("air-log: WARNING sidecar cap %llu bytes reached - AIR "
               "LOG NOT WRITING for the rest of this Debug session "
               "(commanded != writing; gate disables the stream)\n",
               (unsigned long long)kMaxSessionBytes);
        publish_locked();
        return;
    }
    if (fd_ >= 0 && now_ms - last_sync_ms_ >= (uint64_t)kSyncMs) {
        last_sync_ms_ = now_ms;
        (void)sync_locked();
    }
    publish_locked();
}

void Writer::flush(uint64_t now_ms) {
    std::lock_guard<std::mutex> lk(writer_mu_);
    if (!session_active_ && queue_size() && enabled_fn_())
        begin_locked();
    if (!session_active_) {
        drop_queue();
        publish_locked();
        return;
    }
    if (fd_ < 0 && !capped_) {
        const std::string sd = sd_path_fn_();
        if (!sd.empty()) (void)try_open_locked(sd, now_ms);
    }
    if (fd_ < 0) {
        const size_t queued = queue_size();
        if (queued || !pending_.empty())
            printf("air-log: WARNING sidecar not writing at exit - "
                   "%zu queued chunk(s) and %zu pending byte(s) lost "
                   "(check card space/mount)\n",
                   queued, pending_.size());
        close_locked("exit", now_ms);
        return;
    }
    bool cap_hit = false;
    if (!capped_) {
        std::deque<Chunk> batch;
        {
            std::lock_guard<std::mutex> ilk(intake_mu_);
            batch.swap(queue_);
            queued_bytes_ = 0;
        }
        while (!batch.empty()) {
            const uint64_t total = session_written_ + pending_.size();
            if (total > 0 && total + kCapReserveBytes > kMaxSessionBytes) {
                cap_hit = true;  // B6 reserve, as in tick
                break;
            }
            Chunk chunk = batch.front();
            batch.pop_front();
            Accepted accepted;
            pending_ += reassembler_.feed(chunk, now_ms, &accepted);
            record_accepted(accepted);  // B7; close clears it
        }
        if (!batch.empty()) {
            uint64_t bytes = 0;
            for (const Chunk& c : batch) bytes += c.text.size();
            add_queue_drops(batch.size(), bytes);
        }
        note_rejected_locked();
        if (!cap_hit) pending_ += reassembler_.tick(now_ms);
        publish_locked();
    }
    close_locked(cap_hit ? "cap" : "exit", now_ms);
}

void Writer::set_write_hook_for_test(std::function<void()> hook) {
    std::lock_guard<std::mutex> lk(writer_mu_);
    write_hook_ = std::move(hook);
}

Stats Writer::stats() const {
    Stats s;
    bool active;
    {
        std::lock_guard<std::mutex> lk(snapshot_mu_);
        s = snapshot_stats_;
        active = snapshot_session_active_;
    }
    if (!active) return s;
    std::lock_guard<std::mutex> lk(intake_mu_);
    s.queue_dropped_chunks = queue_stats_.queue_dropped_chunks;
    s.queue_dropped_bytes = queue_stats_.queue_dropped_bytes;
    return s;
}
bool Writer::writing() const { return writing_.load(); }
bool Writer::capped() const { return capped_atomic_.load(); }
bool Writer::faulted() const { return faulted_atomic_.load(); }
std::string Writer::current_sidecar() const {
    std::lock_guard<std::mutex> lk(snapshot_mu_);
    return snapshot_sidecar_;
}
bool Writer::cursor(uint32_t* run, uint64_t* expected) const {
    std::lock_guard<std::mutex> lk(snapshot_mu_);
    if (!snapshot_cursor_valid_) return false;
    if (run) *run = snapshot_run_;
    if (expected) *expected = snapshot_expected_;
    return true;
}
bool Writer::take_resync_request(uint32_t* run, uint64_t* expected) {
    std::lock_guard<std::mutex> lk(snapshot_mu_);
    if (!snapshot_resync_pending_) return false;
    snapshot_resync_pending_ = false;
    if (run) *run = snapshot_resync_run_;
    if (expected) *expected = snapshot_resync_expected_;
    return true;
}

// ---- B7 seam --------------------------------------------------------
// Arrival classification is Other for EVERY chunk: text
// presence on the wire is not proof the reassembler will
// accept it (absurd offset, duplicate, stale proof), so
// commanded RUNNING/liveness move only on poll_accepted
// feedback. Uncommanded loud/disable and capability still
// fire at arrival on any chunk (C17).
Gate::Actions note_arrival(Gate& gate, Writer& writer,
                           const Chunk& chunk, uint64_t now_ms,
                           bool sidecar_ok) {
    Gate::Actions a =
        gate.on_chunk(now_ms, Gate::ChunkKind::Other, sidecar_ok);
    writer.submit(chunk);
    return a;
}

bool poll_accepted(Gate& gate, Writer& writer, uint64_t now_ms,
                   bool sidecar_ok, AcceptedEvidence* evidence,
                   Gate::Actions* actions) {
    AcceptedEvidence e;
    while (writer.take_accepted(&e)) {
        if (!gate.commanded()) continue;  // stale; arrival answered it
        if (evidence) *evidence = e;
        Gate::Actions a = gate.on_chunk(now_ms, e.kind, sidecar_ok);
        if (actions) *actions = a;
        return true;
    }
    return false;
}

namespace {
Writer& global_writer() {
    static Writer* w = new Writer([] { return sd_log::current_path(); },
                                  [] { return sd_log::enabled(); });
    return *w;
}
}  // namespace

void submit(const Chunk& chunk) { global_writer().submit(chunk); }
void flush() { global_writer().flush(steady_ms()); }
Stats stats() { return global_writer().stats(); }
bool writing() { return global_writer().writing(); }
bool capped() { return global_writer().capped(); }
bool faulted() { return global_writer().faulted(); }
std::string current_sidecar() { return global_writer().current_sidecar(); }
bool cursor(uint32_t* run, uint64_t* expected) {
    return global_writer().cursor(run, expected);
}
bool take_resync_request(uint32_t* run, uint64_t* expected) {
    return global_writer().take_resync_request(run, expected);
}
Gate::Actions note_arrival(Gate& gate, const Chunk& chunk,
                           uint64_t now_ms, bool sidecar_ok) {
    return note_arrival(gate, global_writer(), chunk, now_ms,
                        sidecar_ok);
}
bool poll_accepted(Gate& gate, uint64_t now_ms, bool sidecar_ok,
                   AcceptedEvidence* evidence,
                   Gate::Actions* actions) {
    return poll_accepted(gate, global_writer(), now_ms, sidecar_ok,
                         evidence, actions);
}

}  // namespace air_log
