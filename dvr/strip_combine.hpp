#pragma once
#include <algorithm>
#include <cstdint>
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
    uint64_t us = 0;              // picture time, microseconds (lowest track's sample)
    unsigned ticks = 0;           // 90 kHz duration to the next picture
    std::vector<int> sample;      // per-strip sample index, -1 = hold the previous picture
};

// Pair per-track samples by capture time. stamps_us[k] is track k's samples'
// absolute capture times, increasing, one entry per sample. The plan is in
// time order; a picture appears for every capture any strip has, even one
// only a single strip has (the combiner skips it until every strip has
// produced at least one picture, then holds the missing strips).
inline std::vector<CombinePicture> combine_plan(const std::vector<std::vector<uint64_t>> &stamps_us) {
    // One capture's strips land within a few milliseconds of each other;
    // two captures are a frame apart (16.7 ms at 60 fps). 6 ms sits between.
    constexpr uint64_t kPairToleranceUs = 6000;
    struct At { uint64_t us; unsigned track; unsigned index; };
    std::vector<At> all;
    for (unsigned k = 0; k < stamps_us.size(); ++k)
        for (unsigned i = 0; i < stamps_us[k].size(); ++i)
            all.push_back({stamps_us[k][i], k, i});
    std::sort(all.begin(), all.end(), [](const At &a, const At &b) {
        return a.us < b.us || (a.us == b.us && a.track < b.track);
    });
    std::vector<CombinePicture> plan;
    const unsigned n = unsigned(stamps_us.size());
    for (size_t at = 0; at < all.size();) {
        CombinePicture pic;
        pic.sample.assign(n, -1);
        const uint64_t first = all[at].us;
        size_t end = at;
        while (end < all.size() && all[end].us - first <= kPairToleranceUs) {
            const At &a = all[end];
            if (pic.sample[a.track] < 0)
                pic.sample[a.track] = int(a.index);
            ++end;
        }
        // The picture's time is the lowest track's sample in the group: the
        // most stable anchor, so output durations stay on the nominal grid
        // instead of jittering with whichever strip happens to be earliest.
        uint64_t anchor = 0;
        unsigned lowest = n;
        for (size_t i = at; i < end; ++i)
            lowest = std::min(lowest, all[i].track);
        for (size_t i = at; i < end; ++i)
            if (all[i].track == lowest) { anchor = all[i].us; break; }
        pic.us = anchor;
        plan.push_back(std::move(pic));
        at = end;
    }
    // Durations from consecutive picture times, rounded cumulatively like
    // ExportSource::sample so fractional rates do not drift; the last
    // picture lasts as long as the one before it (nominal if it is alone).
    for (size_t i = 0; i < plan.size(); ++i) {
        const uint64_t next = i + 1 < plan.size() ? plan[i + 1].us : plan[i].us;
        const uint64_t base = plan[0].us;
        const uint64_t end_ticks = ((next - base) * 90 + 500) / 1000;
        const uint64_t start_ticks = ((plan[i].us - base) * 90 + 500) / 1000;
        plan[i].ticks = unsigned(end_ticks > start_ticks ? end_ticks - start_ticks : 0);
    }
    if (!plan.empty() && plan.back().ticks == 0)
        plan.back().ticks = plan.size() > 1 ? plan[plan.size() - 2].ticks : 1500;
    for (size_t i = 0; i + 1 < plan.size(); ++i)
        if (plan[i].ticks == 0) plan[i].ticks = 1500;
    return plan;
}
} // namespace dvr
