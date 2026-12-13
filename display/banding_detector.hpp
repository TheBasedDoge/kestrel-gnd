#pragma once
// Banding detector (run 83): span near refresh + high presented
// repeat fraction = strip bands of different frame ages. Severe
// misses it (arrival early). Log/OSD only, never actuates.
// Measured: clean span p95 11.7ms repeat 2%; banding 15.3ms 16-27%.
namespace display {
struct BandingDetector {
    bool on=false; unsigned cand=0, clear=0;
    double span_p95_ms=-1, repeat_pct=0;
    // returns 1 assert, -1 clear, 0 none
    int tick(bool tear_live, double span_p95_us, unsigned total,
             unsigned repeat, unsigned pictures) {
        span_p95_ms = span_p95_us>=0 ? span_p95_us/1000.0 : -1;
        repeat_pct = total ? 100.0*repeat/total : 0;
        const bool cand_now = tear_live && total>=100 && pictures>=100 &&
            span_p95_us>=14000 && repeat_pct>=8.0;
        if (!on) {
            clear=0;
            if (cand_now && ++cand>=2) { on=true; cand=0; return 1; }
            if (!cand_now) cand=0;
        } else {
            cand=0;
            if (!cand_now && ++clear>=2) { on=false; clear=0; return -1; }
            if (cand_now) clear=0;
        }
        return 0;
    }
    void reset(){ on=false; cand=clear=0; }
};
} // namespace display
