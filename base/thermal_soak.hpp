#pragma once
// Codec Clock thermal soak state (run 45 audit): the ground unit's
// 1 Hz temperature tick while VIDEO > Codec Clock is raised. Pure
// state, no I/O - the caller writes the sysfs parameter and prints.
//
// What it fixes over the old inline tick in app/ascent_main.cpp:
// - The 100 C revert to 300 MHz latched. Before, the setting still
//   read 500, so every 1 Hz tick rewrote 300 and printed the revert
//   line again for as long as the SoC stayed hot, and the 10 s soak
//   line then claimed "codec clock 500 MHz" while the decoder was
//   actually at 300. The latch clears when the setting changes, so
//   the effective clock is exactly what it was (300 until the user
//   changes the setting or restarts) - only the spam and the lying
//   log line go.
// - Peak temperature and seconds spent raised ride the soak line, so
//   a codec-500 soak verdict (still climbing? plateaued where?) is
//   readable from the log instead of reconstructed from 10 s samples.
// - A missing temperature reading while raised is said at once and
//   re-said on the existing 10-tick log cadence for as long as it
//   stays missing, with blind_s() counting the blind seconds
//   (run104 L26; before, warned once and raised_s froze, so a long
//   blind stretch read as a moment). No auto-revert/time-cap: that
//   constant is Alex's decision, not invented here. Raised seconds
//   keep counting while blind - the clock is still raised.
struct ThermalSoak {
    enum class Action { None, Log, Revert, LogUnavailable };

    // One tick. setting_mhz is the saved Codec Clock (0 = DEFAULT);
    // temp_x100 is valid only when temp_valid.
    Action tick(int setting_mhz, bool temp_valid, int temp_x100) {
        if (setting_mhz != setting_) {
            setting_ = setting_mhz;
            reverted_ = false;
            peak_x100_ = 0;
            raised_s_ = 0;
            log_ticks_ = 0;
            blind_s_ = 0;
        }
        if (setting_ <= 0) return Action::None;
        if (!temp_valid) {
            if (setting_ > 300 && !reverted_) raised_s_++;
            blind_s_++;
            // First blind tick, then every 10th: the soak log cadence.
            return blind_s_ % 10 == 1 ? Action::LogUnavailable
                                      : Action::None;
        }
        blind_s_ = 0;
        if (temp_x100 > peak_x100_) peak_x100_ = temp_x100;
        if (temp_x100 >= 10000 && setting_ > 300 && !reverted_) {
            reverted_ = true;
            return Action::Revert;
        }
        if (setting_ > 300 && !reverted_) raised_s_++;
        if (++log_ticks_ >= 10) {
            log_ticks_ = 0;
            return Action::Log;
        }
        return Action::None;
    }

    int setting() const { return setting_; }
    // What the decoder actually runs: the setting, or 300 once the
    // thermal revert has latched.
    int actual_mhz() const { return reverted_ ? 300 : setting_; }
    bool reverted() const { return reverted_; }
    void retry_revert() { reverted_ = false; }
    void reset_latch() { reverted_ = false; setting_ = -1; }  // re-pick generation
    int peak_x100() const { return peak_x100_; }
    int raised_s() const { return raised_s_; }
    // Consecutive seconds with no temperature reading while raised
    // (0 when the last tick had one): the LogUnavailable line's age.
    int blind_s() const { return blind_s_; }

private:
    int setting_ = 0;
    bool reverted_ = false;
    int blind_s_ = 0;
    int peak_x100_ = 0;
    int raised_s_ = 0;
    int log_ticks_ = 0;
};
