#pragma once
// Predictive MCS shadow (VIDEO > Predictive MCS, run 66): log-only
// scoring of whether margin + margin slope predicts an MCS drop
// early enough to be worth a bitrate pre-cut later
// (round12/queue-predictive.md stage P1; P0 offline replay was
// skipped for lack of pulled .frames.csv range logs, so the shadow
// carries at most 3 candidate rules as parallel counters, named in
// the log, and actuation still requires the P0 gate numbers -
// precision >=50% at median lead >=150 ms, false-fire bounded -
// from these live labels). Pure logic, host-tested
// (tools/test/predict_mcs_test.cpp), like radio/link_fallback.hpp.
//
// No actuation exists here or in the caller: no MCS cap (send_caps
// is one attempt per 2 s and re-forms the link - rejected
// permanently), no bitrate scale. OFF is today exactly: the caller
// returns on the one atomic read and Link Fallback is untouched. The shadow
// runs Link Fallback ON and OFF alike (it has its own housekeeping tick; it
// cannot ride link_fallback_housekeeping, which returns at once Link-Fallback-off,
// and clean labels need Link-Fallback-off flights).
//
// Inputs are the published Link Fallback atomics, with their known flaws
// logged rather than hidden: margin mixes a windowed mean SNR with
// the newest frame's MCS label, and live FEC has no age flag (the
// caller tracks first-seen and treats >1 s unchanged as absent).
#include <cstdint>

namespace predict {

// One 100 ms sample, as the caller builds it from the atomics.
struct Sample {
    bool valid = false;        // linked, counters sane, margin inputs present
    double margin_db = 99.0;   // link_fallback::margin_db(mean SNR, newest label)
    double slope_db_s = 0.0;   // margin slope, trailing window (History)
    bool slope_valid = false;  // enough same-row history to say
    double resent_rate = 0.0;  // resent / known over the tick
    double fec = 0.0;          // LDPC error ratio 0..1
    bool fec_valid = false;    // fresh (<1 s) and not bogus (~100%)
};

// Margin history: 10 x 100 ms ring. The caller resets it on an MCS
// label or bandwidth change (margin jumps UP when the row drops;
// a slope across that is fiction) and on link loss. Slope is least
// squares over the trailing 500 ms, valid only with >=4 points
// spanning >=300 ms - a two-point slope at 100 ms cadence is noise
// dressed as prediction.
class History {
public:
    void reset() { n_ = 0; head_ = 0; }
    void push(uint64_t t_ms, double margin_db) {
        t_[head_] = t_ms;
        m_[head_] = margin_db;
        head_ = (head_ + 1) % kN;
        if (n_ < kN) n_++;
    }
    int size() const { return n_; }
    // Least-squares slope dB/s over points within 500 ms of the
    // newest; false where the window cannot say.
    bool slope(double& out_db_s) const {
        if (n_ < 4) return false;
        const uint64_t newest = t_[(head_ + kN - 1) % kN];
        double st = 0, sm = 0, stt = 0, stm = 0;
        int n = 0;
        uint64_t oldest = newest;
        for (int i = 0; i < n_; i++) {
            const int idx = (head_ + kN - n_ + i) % kN;
            if (newest - t_[idx] > 500) continue;
            const double ts = (double)((int64_t)t_[idx] - (int64_t)newest) / 1000.0;  // <= 0 s
            st += ts; sm += m_[idx]; stt += ts * ts; stm += ts * m_[idx];
            if (t_[idx] < oldest) oldest = t_[idx];
            n++;
        }
        if (n < 4 || newest - oldest < 300) return false;
        const double den = n * stt - st * st;
        if (den == 0) return false;
        out_db_s = (n * stm - st * sm) / den;
        return true;
    }
private:
    static constexpr int kN = 10;
    uint64_t t_[kN] = {};
    double m_[kN] = {};
    int n_ = 0, head_ = 0;
};

// The candidate rules (P0 grid survivors would replace these; until
// then exactly these three, named in every log line):
//   A: margin < 4 dB, slope < -4 dB/s, resent corroboration
//   B: margin < 2 dB, slope < -2 dB/s, no corroboration
//   C: margin < 6 dB, slope < -6 dB/s, resent or fresh FEC >= 2%
struct Rule {
    char name;
    double margin_lt;
    double slope_lt;
    int corroboration;   // 0 none, 1 resent>0, 2 resent>0 or fec>=2%
};
inline constexpr Rule kRules[3] = {
    {'A', 4.0, -4.0, 1},
    {'B', 2.0, -2.0, 0},
    {'C', 6.0, -6.0, 2},
};
inline constexpr int kRuleCount = 3;
inline constexpr uint64_t kRefractoryMs = 1000;  // per rule
inline constexpr uint64_t kVerdictMs = 500;      // label window after a fire

inline bool fires(const Rule& r, const Sample& s) {
    if (!s.valid || !s.slope_valid) return false;
    if (!(s.margin_db < r.margin_lt && s.slope_db_s < r.slope_lt)) return false;
    if (r.corroboration == 1) return s.resent_rate > 0;
    if (r.corroboration == 2)
        return s.resent_rate > 0 || (s.fec_valid && s.fec >= 0.02);
    return true;
}

// Sample validity from the raw published inputs: SNR 0 is absent,
// label <= -90 is absent, FEC ~100% is bogus and FEC unchanged for
// over a second is stale (no age flag exists on the source).
inline bool margin_inputs_valid(int snr_x10, int mcs_label) {
    return snr_x10 > 0 && mcs_label > -90;
}
inline bool fec_usable(int fec_x10000, uint64_t age_ms) {
    return fec_x10000 >= 0 && fec_x10000 < 9900 && age_ms <= 1000;
}

}  // namespace predict
