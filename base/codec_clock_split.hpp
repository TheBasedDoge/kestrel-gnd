#pragma once
// Run 89 Codec Clock split: ONE persisted enum.
// 0 both DEFAULT, 1 goggle500, 2 air500, 3 both500,
// 4 goggle600 bench (better cooling there, Alex), 5 goggle600+air500.
// Air 600 stays gated/refused always. Legacy MHz migrates:
// 0->0, 500->3 loud, 300/400/600/garbage->0 loud (legacy 600 is
// NOT goggle600). Rollback run88 reads 1..5 invalid -> DEFAULT loud.
namespace codec_clock_split {
inline bool valid_state(int s) { return s >= 0 && s <= 5; }
inline int air_mhz(int s) { return (s == 2 || s == 3 || s == 5) ? 500 : 0; }
inline int goggle_mhz(int s) {
    return (s == 4 || s == 5) ? 600 : (s == 1 || s == 3) ? 500 : 0;
}
inline const char* name(int s) {
    return s == 1 ? "GOGGLE500" : s == 2 ? "AIR500" :
           s == 3 ? "BOTH500" : s == 4 ? "GOGGLE600-bench" :
           s == 5 ? "GOGGLE600+AIR500-bench" : "DEFAULT-both";
}
// Persisted form is versioned 10+state so legacy garbage 1..5
// cannot resurrect as raised states and rollback reads invalid.
inline int persisted(int s) { return 10 + (valid_state(s) ? s : 0); }
struct Migrated { int state; int stored; bool loud; bool rewritten; };
inline Migrated migrate(int stored) {
    if (stored >= 10 && stored <= 15)
        return {stored - 10, stored, stored != 10, false};
    if (stored == 0) return {0, 10, false, true};
    if (stored == 500) return {3, 13, true, true};
    return {0, 10, true, true};
}
}  // namespace codec_clock_split
