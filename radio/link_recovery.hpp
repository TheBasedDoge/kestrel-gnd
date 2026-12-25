#pragma once
#include <algorithm>
#include <cstdint>
#include <initializer_list>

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

// The radio is reopened by the clock when it brings nothing:
//  - Lost: a link that was up and went down is searched for by the radio, and
//    that search does not always find the air unit again: drive 2026-10-29
//    (Open8030 both ends), the link dropped on a clean signal (SNR 23, MCS 8)
//    and stayed down until the 200 idle reads (ar8030_link.cpp), ~105 s of no
//    picture; the reopen then linked in ~3 s. Once per loss, after
//    lost_reopen_ms().
//  - NoLink: no link for this long since the radio was opened, or the link went:
//    a search stuck from the start, or still after the Lost reopen. Each time
//    again. Only where a unit is paired; with none there is nothing to find.
//  - NoVideo: linked for this long and no video, telemetry or not. The
//    handshake is sent again every 6-15 s meanwhile; this is for when that does
//    not help.
// A bind window's time does not count: it has no video by definition, and a
// reopen ends it.
inline constexpr uint64_t kNoLinkReopenMs = 60000, kNoVideoReopenMs = 100000;
enum class Reopen { No, Lost, NoLink, NoVideo };
struct LinkClock {
    int state;                 // the link's: 2 up, -1 not read yet
    uint64_t lost_ms;          // when it was lost and not reopened for yet, 0: not
    uint64_t down_ms, up_ms;   // when it last went down, came up (0: never)
    uint64_t opened_ms;        // when the radio was opened
    uint64_t data_ms;          // the last video (0: none yet)
    uint64_t bind_ms;          // a bind window last open
    bool paired;               // a unit is paired at all
    bool searched;             // the paired ones are looked for, not one --peer
};
inline Reopen reopen_due(uint64_t now, const LinkClock& c) {
    auto since = [&](std::initializer_list<uint64_t> t) { return now - std::min(now, std::max(std::max(t), c.bind_ms)); };
    if (!c.opened_ms) return Reopen::No;
    if (c.lost_ms && since({c.lost_ms}) >= lost_reopen_ms(c.searched && c.paired)) return Reopen::Lost;
    if (c.state != 2) return c.paired && since({c.opened_ms, c.down_ms}) >= kNoLinkReopenMs ? Reopen::NoLink : Reopen::No;
    return since({c.opened_ms, c.up_ms, c.data_ms}) >= kNoVideoReopenMs ? Reopen::NoVideo : Reopen::No;
}
// A bandwidth retune may briefly drop the link. If it does not return,
// resume ordinary loss recovery even when no further state event arrives.
// Only a known state counts: -1 (no reading yet, e.g. right after the socket
// was reopened) is neither down nor up.
inline bool retune_grace_expired(uint64_t now, uint64_t down_since, int state) {
    return down_since && state >= 0 && state != 2 && now >= down_since && now - down_since > kRetuneGraceMs;
}
}
