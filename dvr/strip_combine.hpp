#pragma once
#include <algorithm>
#include <cstdint>
#include <array>
#include <functional>
#include <vector>

namespace dvr {
// Pairing plan for the on-device DVR strip combine: which sample of each
// strip track makes each joined picture.
//
// Each strip track's samples carry the capture time of their picture: the
// track's start stamp (the first sample's capture time, in microseconds,
// recorded in the file's comment) plus its MP4 timestamps. A strip that
// dropped a picture is missing a sample, so the plan pairs by time, not by
// index: samples from different tracks whose times fall within one capture
// make one picture, and a missing strip holds its previous picture.
//
// Two things keep the pairing exact. First, the MP4 timestamps are
// cumulative durations snapped to the nominal frame time when within a
// quarter of it, so a dropped picture shows as a 2x gap in that track's
// timeline while the other tracks' timelines stay on the same grid - the
// same capture lands on the same timestamp in every track that has it.
// Second, the per-track timelines drift apart only by the snapping error
// of the dropped gaps (a fraction of a millisecond per drop, a random walk
// over drops), so a 6 ms window - under half a frame, over any realistic
// drift - groups one capture's strips without ever merging two captures.
// The strips' overlap rows, from their coded heights. Each strip codes
// `ov` rows past each join it shares (Strip Overlap: 16 today, 8 in the
// MILD/STRONG profiles), so sum(coded) = picture height + 2*ov*(n-1).
// The recording's comment did not name the overlap (older files name
// neither it nor the coded heights), and assuming 16 made every
// overlap-8 recording fail combine with a dimension error (MILD coded
// 264/272/272/320 sums to 1128, which at ov=16 joins to 1032, not
// 1080). Infer it instead: the picture height is the supported one for
// the width, and only an even ov in [0,64] (StripLayout::make's range)
// that lands exactly on it counts. Returns ov, or -1 when no supported
// picture height fits; *height_out gets the picture height on success.
inline int combine_overlap(const std::vector<unsigned> &coded_by_strip, unsigned width,
                           unsigned *height_out) {
    const unsigned n = unsigned(coded_by_strip.size());
    if (n < 2 || n > 4) return -1;
    unsigned sum = 0;
    for (unsigned c : coded_by_strip) {
        if (!c || (c & 1)) return -1;
        sum += c;
    }
    const unsigned picture = width == 1920 ? 1080 : width == 1280 ? 720 : width == 960 ? 540 : 0;
    if (!picture || sum < picture) return -1;
    const unsigned excess = sum - picture, joins = 2 * (n - 1);
    if (excess % joins) return -1;
    const unsigned ov = excess / joins;
    if (ov > 64 || (ov & 1)) return -1;
    if (height_out) *height_out = picture;
    return int(ov);
}

struct CombinePicture {
    uint64_t us = 0;
    unsigned ticks = 0;
    unsigned n = 0;
    std::array<int, 4> sample{-1, -1, -1, -1};
};

// Streaming pairing plan: O(tracks) state, no stamps/plan vectors. The
// old plan materialised every sample stamp, a sorted copy of all of
// them, and a heap vector per picture - O(pictures) RAM on top of the
// MP4 index, for a job whose decoders/encoder already pressure CMA.
// Ticks need the next picture's time, so emission lags one picture.
class CombinePlanner {
  public:
    using Stamp = std::function<uint64_t(unsigned track, unsigned index)>;
    CombinePlanner(unsigned tracks, const unsigned *counts, Stamp stamp)
        : n_(tracks), stamp_(std::move(stamp)) {
        for (unsigned k = 0; k < n_ && k < 4; ++k) counts_[k] = counts[k];
    }
    bool next(CombinePicture &out) {
        CombinePicture pic;
        if (!generate(pic)) {
            if (!have_) return false;
            out = pending_;
            out.ticks = prev_ticks_ ? prev_ticks_ : 1500;
            have_ = false;
            return true;
        }
        if (!have_) {
            pending_ = pic;
            first_us_ = pic.us;
            have_ = true;
            return next(out);
        }
        out = pending_;
        const uint64_t end = ((pic.us - first_us_) * 90 + 500) / 1000;
        const uint64_t start = ((out.us - first_us_) * 90 + 500) / 1000;
        out.ticks = unsigned(end > start ? end - start : 1500);
        prev_ticks_ = out.ticks;
        pending_ = pic;
        return true;
    }
  private:
    bool generate(CombinePicture &pic) {
        uint64_t first = ~uint64_t(0);
        for (unsigned k = 0; k < n_; ++k)
            if (idx_[k] < counts_[k]) first = std::min(first, stamp_(k, idx_[k]));
        if (first == ~uint64_t(0)) return false;
        pic = {};
        pic.n = n_;
        unsigned lowest = n_;
        for (unsigned k = 0; k < n_; ++k) {
            while (idx_[k] < counts_[k] && stamp_(k, idx_[k]) - first <= 6000) {
                if (pic.sample[k] < 0) {
                    pic.sample[k] = int(idx_[k]);
                    if (k < lowest) { lowest = k; pic.us = stamp_(k, idx_[k]); }
                }
                ++idx_[k];  // duplicates in-window consumed, as the old plan did
            }
        }
        return true;
    }
    unsigned n_;
    std::array<unsigned, 4> counts_{}, idx_{};
    Stamp stamp_;
    CombinePicture pending_;
    bool have_ = false;
    uint64_t first_us_ = 0;
    unsigned prev_ticks_ = 0;
};

inline std::vector<CombinePicture> combine_plan(const std::vector<std::vector<uint64_t>> &stamps_us) {
    std::vector<CombinePicture> plan;
    if (stamps_us.empty() || stamps_us.size() > 4) return plan;
    unsigned counts[4]{};
    size_t total = 0;
    for (unsigned k = 0; k < stamps_us.size(); ++k) {
        counts[k] = unsigned(stamps_us[k].size());
        total = std::max(total, stamps_us[k].size());
    }
    plan.reserve(total);
    CombinePlanner planner(unsigned(stamps_us.size()), counts,
                           [&](unsigned k, unsigned i) { return stamps_us[k][i]; });
    CombinePicture pic;
    while (planner.next(pic)) plan.push_back(pic);
    return plan;
}
} // namespace dvr
