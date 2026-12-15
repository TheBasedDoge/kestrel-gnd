#pragma once
#include "base/codec_clock_split.hpp"
// Run 88 simplification: tombstone migration for deleted controls.
//
// Deleted geometry/encoder/540/AUTO/Span-Target surface must not
// survive as invisible persisted state (the Early 50->65 trap):
// every deleted key keeps its Setting<> definition (tombstone, so
// a rollback build reads the rewritten standard value, never the
// old non-default), and startup resolves stored -> standard here,
// loudly, before link config is read or anything is sent. The
// standard values are then sent explicitly at link-up through the
// retained send paths (88a), driving an air unit still holding a
// MILD/STRONG/Fast tuple back to standard; send-code/record-field
// deletion is 88b, after a flown standard air record.
//
// Standard geometry (at 4 strips): CURRENT 5/4/4/4, joins
// 320/576/832, coded 336/288/288/264, overlap 16, row-proportional
// bits, vendor encoder defaults. Early Strip dial restored
// run 90 (Alex): 500..800 step 50, default 650, persisted loud.
// Codec Clock KEPT+SPLIT (run 89): one six-state enum; legacy
// 500 -> both-500 loud, invalid -> both-DEFAULT loud. Strip
// Overlap persisted: valid 0/1/2 (16/8/0) honoured across boot,
// invalid -> 0 rewrite counted. Manual
// Phase persisted run101 (Alex): valid -6..+8 honoured,
// invalid rewrite 0; front_phase tombstone stays 0.
// Strips count is NOT forced (default 2 vs frozen 4-strip geometry
// is stated policy: honoured, loud in link-up/record, geometry
// claims void unless strips=4).

namespace prune88 {

struct Stored {
    int early_strip_frac = 650;
    int binning_filter = 0;
    int codec_clock = 10;  // raw stored: legacy MHz or run89 enum
    int rdo_skip = 0;
    int strip_shape = 0;
    int loop_filter = 1;  // polarity: 1 = vendor ON = standard
    int strip_geom = 0;
    int search_prune = 0;
    int strip_overlap = 0;
    int chroma_qp = 0;
    int binned544 = 0;
    int debug540 = 0;
    int phase_auto = 0;
    int span_target = 0;
    int slack_floor_us = 6000;
    int phase_target_ms = 0;
    int front_phase = 0;
};

struct Resolved {
    Stored value;       // what runs / is sent
    int rewrites = 0;   // keys whose stored value was non-standard
    bool codec_loud = false;  // any persisted 500 honoured, must be loud
    bool codec_migrated = false; // legacy MHz rewritten to enum
};

inline Resolved resolve(const Stored& s) {
    Resolved r;
    r.value = Stored{};  // standard tuple
    auto count = [&](int stored, int standard) {
        if (stored != standard) ++r.rewrites;
    };
    // Early dial: valid honoured, invalid -> 650 loud rewrite.
    if (s.early_strip_frac >= 500 && s.early_strip_frac <= 800 &&
        s.early_strip_frac % 50 == 0)
        r.value.early_strip_frac = s.early_strip_frac;
    else if (s.early_strip_frac != 650) ++r.rewrites;
    count(s.binning_filter, 0);
    count(s.rdo_skip, 0);
    count(s.strip_shape, 0);
    count(s.loop_filter, 1);
    count(s.strip_geom, 0);
    count(s.search_prune, 0);
    // Strip Overlap: valid 0/1/2 honoured (persisted menu value,
    // held loud until stripoverlap capability); invalid -> 0,
    // rewrite counted, never clamped to 2.
    if (s.strip_overlap >= 0 && s.strip_overlap <= 2)
        r.value.strip_overlap = s.strip_overlap;
    else ++r.rewrites;
    count(s.chroma_qp, 0);
    count(s.binned544, 0);
    count(s.debug540, 0);
    count(s.phase_auto, 0);
    count(s.span_target, 0);
    count(s.slack_floor_us, 6000);
    if (s.phase_target_ms >= -6 && s.phase_target_ms <= 8)
        r.value.phase_target_ms = s.phase_target_ms;
    else if (s.phase_target_ms != 0) ++r.rewrites;
    count(s.front_phase, 0);
    // Codec Clock split (run 89): one enum, legacy migration.
    const auto cm = codec_clock_split::migrate(s.codec_clock);
    r.value.codec_clock = cm.stored;
    r.codec_loud = cm.loud;
    r.codec_migrated = cm.rewritten;
    if (cm.rewritten) ++r.rewrites;
    return r;
}

}  // namespace prune88
