#pragma once
#include <cstdint>
// Observing-only park detection for the bb watchdog (run 54 audit):
// with the intervention disabled (the default), a radio thread parked
// in an untimed SDK call was completely silent - the watchdog thread
// printed "disabled" at boot and exited, so the one symptom that
// would justify arming it left no trace in the log. This pure state
// turns the same alive stamp the armed watchdog judges into one
// "parked" line per episode and one "recovered" line when the loop
// comes back round. It never intervenes; arming stays the user's
// call (--bbwatchdog=1 / bb_watchdog: 1), exactly as before.
struct ParkWatch {
    enum class Event { None, Parked, Recovered };

    // One 1 Hz tick. last_alive_s is the radio loop's last sign of
    // life (0 = it has not started yet, never a park). The threshold
    // is the armed deadline (20 s): the loop goes round about twice
    // a second, so 20 s of silence is a parked thread, not a slow
    // pass - and a park shorter than the armed deadline would not
    // have been acted on anyway, so it is not reported either.
    Event tick(uint64_t now_s, uint64_t last_alive_s, uint64_t threshold_s) {
        if (!last_alive_s || now_s < last_alive_s) return Event::None;
        const uint64_t silent_s = now_s - last_alive_s;
        if (!parked_ && silent_s >= threshold_s) {
            parked_ = true;
            parked_since_s_ = last_alive_s;
            return Event::Parked;
        }
        if (parked_ && silent_s < threshold_s) {
            // The loop moved again. Duration is to the newest alive
            // stamp, so a park that ended between ticks still reads
            // its true length, not the tick's.
            parked_ = false;
            last_park_s_ = last_alive_s > parked_since_s_
                               ? last_alive_s - parked_since_s_ : 0;
            return Event::Recovered;
        }
        return Event::None;
    }

    bool parked() const { return parked_; }
    uint64_t last_park_s() const { return last_park_s_; }

private:
    bool parked_ = false;
    uint64_t parked_since_s_ = 0;
    uint64_t last_park_s_ = 0;
};
