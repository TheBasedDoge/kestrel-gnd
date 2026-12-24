#pragma once
#include <cstdint>

namespace radio {
// A drop right after a bandwidth change that is back within this long is the
// same link re-forming, not a new one.
inline constexpr uint64_t kRetuneGraceMs = 3000;
// Taking turns (a radio that refused the candidate list), the AP the radio
// looks for is named to it again this often within its turn: a unit that
// came on after being named was taken only once named again (#35, logs on
// the VR04 HD Pro). With the list taken there is nothing to name again:
// whichever unit is on links (on the SteadyDigital, 0.1-0.9 s from the
// connect with another unit named, 2026-12-10).
inline constexpr uint64_t kApRenameMs = 1500;
// A lost link not back reopens the radio after this long: 40 s while paired
// units are looked for, 12 s for a --peer of the session (from before #35).
// The reopen takes the loop away ~4 s (the bring-up and its handshake) and
// restarts the radio: a unit back from a battery swap (an Ascent Lite+ takes
// ~13 s to its radio) waited out a reopen at 12 s, where at 40 s it had long
// linked. A radio stuck in its search (2026-10-29: ~105 s down on a clean
// signal, ~3 s after the reopen) is still reopened, later.
inline constexpr uint64_t kLostReopenMs = 12000, kLostReopenNamedMs = 40000;
inline uint64_t lost_reopen_ms(bool paired_searched) { return paired_searched ? kLostReopenNamedMs : kLostReopenMs; }
// A bandwidth retune may briefly drop the link. If it does not return,
// resume ordinary loss recovery even when no further state event arrives.
// Only a known state counts: -1 (no reading yet, e.g. right after the socket
// was reopened) is neither down nor up.
inline bool retune_grace_expired(uint64_t now, uint64_t down_since, int state) {
    return down_since && state >= 0 && state != 2 && now >= down_since && now - down_since > kRetuneGraceMs;
}
}
