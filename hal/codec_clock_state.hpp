#pragma once
// Ground codec-clock state (MHz), shared by the radio (which
// applies the setting), ascent_main (thermal soak / record) and
// the strips thread (shadow-line context: reap times are not
// comparable across clock cells). Moved out of decode_defer
// run103: it is codec-clock state, not decode-defer state.
// decode_defer::codec_clock_* wrappers remain for ascent_main
// until its owner migrates those call sites.
#include <atomic>

namespace codec_clock {

inline std::atomic<int>& mhz() {  // commanded goggle MHz (0: DEFAULT)
    static std::atomic<int> m{0};
    return m;
}
inline std::atomic<int>& actual_mhz() {  // thermal actual
    static std::atomic<int> m{0};
    return m;
}
inline std::atomic<int>& retained() {  // DEFAULT but live register retained raised
    static std::atomic<int> m{0};
    return m;
}

}  // namespace codec_clock
