// Run 88 tombstone migration (base/prune88.hpp): fresh and
// migrated-non-default settings converge to the identical sent
// tuple; Codec 500 honoured loud, 600/300/400 rewritten DEFAULT.
#include "base/prune88.hpp"

#include <cstdio>
#include <initializer_list>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

bool same(const prune88::Stored& a, const prune88::Stored& b) {
    return a.early_strip_frac == b.early_strip_frac &&
           a.binning_filter == b.binning_filter &&
           a.codec_clock == b.codec_clock &&
           a.rdo_skip == b.rdo_skip && a.strip_shape == b.strip_shape &&
           a.loop_filter == b.loop_filter &&
           a.strip_geom == b.strip_geom &&
           a.search_prune == b.search_prune &&
           a.strip_overlap == b.strip_overlap &&
           a.chroma_qp == b.chroma_qp && a.binned544 == b.binned544 &&
           a.debug540 == b.debug540 && a.phase_auto == b.phase_auto &&
           a.span_target == b.span_target &&
           a.slack_floor_us == b.slack_floor_us &&
           a.phase_target_ms == b.phase_target_ms &&
           a.front_phase == b.front_phase;
}
}  // namespace

int main() {
    using namespace prune88;

    // Fresh defaults: no rewrites, standard tuple, codec quiet.
    {
        const auto r = resolve(Stored{});
        CHECK(r.rewrites == 0, "fresh rewrites %d", r.rewrites);
        CHECK(!r.codec_loud, "fresh codec loud");
        CHECK(same(r.value, Stored{}), "fresh tuple standard");
    }
    // Every knob non-default at once (STRONG tuple + Fast Encode +
    // 540 packed + AUTO + Span Target + sub-4 floor + Phase dial):
    // converges to the fresh tuple, every key counted.
    {
        Stored s;
        s.early_strip_frac = 550; s.binning_filter = 1;
        s.rdo_skip = 1; s.strip_shape = 2; s.loop_filter = 0;
        s.strip_geom = 2; s.search_prune = 3; s.strip_overlap = 1;
        s.chroma_qp = 2; s.binned544 = 1; s.debug540 = 0x1ff;
        s.phase_auto = 1; s.span_target = 1; s.slack_floor_us = 2000;
        s.phase_target_ms = 2; s.front_phase = 1;
        const auto r = resolve(s);
        CHECK(r.rewrites == 13, "all-nondefault rewrites %d (early+phase+overlap honoured)", r.rewrites);
        CHECK(r.value.strip_overlap == 1, "overlap 8 honoured across boot");
        CHECK(r.value.phase_target_ms == 2, "phase persisted honoured run101");
        CHECK(r.value.early_strip_frac == 550, "early dial 550 honoured run90");
        CHECK(r.value.loop_filter == 1, "loop filter polarity 0->1");
        CHECK(r.value.early_strip_frac == 550, "early dial restored");
        CHECK(r.value.debug540 == 0, "debug540 packed zero");
        CHECK(r.value.phase_auto == 0, "AUTO -> MANUAL");
    }
    // Codec Clock split run89: legacy 0->bothDEF, 500->both500
    // loud rewritten, enum 1/2/3 honoured loud no rewrite,
    // 600/300/400/garbage -> bothDEFAULT loud never 500.
    {
        Stored s;
        s.codec_clock = 0;
        auto r = resolve(s);
        CHECK(r.value.codec_clock == 10 && !r.codec_loud && r.rewrites == 1, "legacy 0 both DEFAULT versioned");
        s.codec_clock = 500; r = resolve(s);
        CHECK(r.value.codec_clock == 13 && r.codec_loud && r.codec_migrated && r.rewrites == 1, "legacy 500 both500 loud");
        CHECK(codec_clock_split::air_mhz(r.value.codec_clock-10) == 500 && codec_clock_split::goggle_mhz(r.value.codec_clock-10) == 500, "both500 derived");
        for (int st : {1, 2, 3}) {
            s.codec_clock = 10 + st; r = resolve(s);
            CHECK(r.value.codec_clock == 10 + st && r.codec_loud && !r.codec_migrated && r.rewrites == 0, "enum %d honoured", st);
            s.codec_clock = st; r = resolve(s);
            CHECK(r.value.codec_clock == 10 && r.codec_loud, "legacy garbage %d not raised", st);
        }
        CHECK(codec_clock_split::air_mhz(1) == 0 && codec_clock_split::goggle_mhz(1) == 500, "goggle only");
        CHECK(codec_clock_split::air_mhz(2) == 500 && codec_clock_split::goggle_mhz(2) == 0, "air only");
        // Run99: goggle-600 is session-only. Stored 14/15 from an
        // older build downgrade loud at boot (air half kept).
        s.codec_clock = 14; r = resolve(s);
        CHECK(r.value.codec_clock == 10 && r.codec_loud && r.codec_migrated, "stored goggle600 downgrades DEFAULT");
        s.codec_clock = 15; r = resolve(s);
        CHECK(r.value.codec_clock == 12 && r.codec_loud && r.codec_migrated, "stored goggle600+air500 downgrades AIR500");
        CHECK(codec_clock_split::persisted(4) == 10 && codec_clock_split::persisted(5) == 12, "600 never persisted");
        CHECK(codec_clock_split::air_mhz(4) == 0 && codec_clock_split::goggle_mhz(4) == 600, "goggle600 bench");
        CHECK(codec_clock_split::air_mhz(5) == 500 && codec_clock_split::goggle_mhz(5) == 600, "goggle600+air500");
        for (int bad : {600, 400, 300, 999, -1, 4}) {
            s.codec_clock = bad;
            const auto b = resolve(s);
            CHECK(b.value.codec_clock == 10 && b.codec_loud && b.codec_migrated && b.rewrites == 1, "codec %d -> both DEFAULT loud", bad);
        }
        // Rollback semantics: run88 resolve equivalent is invalid
        // 1/2/3 -> DEFAULT (documented; enum values are not MHz).
        CHECK(codec_clock_split::migrate(11).state == 1 && codec_clock_split::migrate(1).state == 0, "versioned enum");
    }
    // Strip Overlap persisted (contract v1): valid 0/1/2
    // (16/8/0) honoured with no rewrite; invalid -> 0 with the
    // rewrite counted, never clamped to 2.
    {
        for (int v : {0, 1, 2}) {
            Stored s; s.strip_overlap = v;
            const auto r = resolve(s);
            CHECK(r.value.strip_overlap == v && r.rewrites == 0,
                  "overlap %d honoured, rewrites %d", v, r.rewrites);
        }
        for (int v : {-1, 3, 99}) {
            Stored s; s.strip_overlap = v;
            const auto r = resolve(s);
            CHECK(r.value.strip_overlap == 0 && r.rewrites == 1,
                  "overlap invalid %d -> 0 counted, got %d/%d", v,
                  r.value.strip_overlap, r.rewrites);
        }
    }
    // Invalid/out-of-range deleted values still standardise.
    {
        Stored s;
        s.strip_shape = 99; s.early_strip_frac = -5;
        s.slack_floor_us = 12345; s.phase_target_ms = -99;
        const auto r = resolve(s);
        CHECK(same(r.value, Stored{}), "garbage standardises");
        CHECK(r.rewrites == 4, "garbage rewrites %d", r.rewrites);
    }
    if (failures) std::printf("prune88: %d failures\n", failures);
    else std::printf("prune88: all checks passed\n");
    return failures ? 1 : 0;
}
