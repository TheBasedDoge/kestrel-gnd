#pragma once
#include <cstdint>

namespace radio {
// A drop right after a bandwidth change that is back within this long is the
// same link re-forming, not a new one.
inline constexpr uint64_t kRetuneGraceMs = 3000;
// With no link, the AP the radio looks for is named to it again this often.
// Named once, the radio links with a unit that is already on, or comes on
// within a few seconds; one that came on later was not taken until the AP
// was set again (a battery swap with the unit alone in its 20 s turn: no link
// until the next unit's turn ended, 71 s; every link after a loss came 0-2 s
// after a BB_SET_AP_MAC). Every 1.5 s: a unit coming on links within ~2 s
// of its radio being up, and three namings fit in another unit's 4 s turn.
inline constexpr uint64_t kApRenameMs = 1500;
// A lost link not back reopens the radio after this long: 12 s, from before
// the AP was named again; where it is (paired units searched for on the
// native radio), 40 s. Every link after a loss came within 1 s of a naming,
// and the reopen took the loop away for ~4 s (the bring-up and its
// handshake), sent to whichever unit had the turn: it fell in another unit's
// turn and stretched it to 8 s while the swapped one, booting, waited.
inline constexpr uint64_t kLostReopenMs = 12000, kLostReopenNamedMs = 40000;
// A bandwidth retune may briefly drop the link. If it does not return,
// resume ordinary loss recovery even when no further state event arrives.
// Only a known state counts: -1 (no reading yet, e.g. right after the socket
// was reopened) is neither down nor up.
inline bool retune_grace_expired(uint64_t now, uint64_t down_since, int state) {
    return down_since && state >= 0 && state != 2 && now >= down_since && now - down_since > kRetuneGraceMs;
}
}
