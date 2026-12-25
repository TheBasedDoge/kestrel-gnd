#pragma once
// The paired air units, and how a receiver looks for them.
//
// Native receivers (the AR9311s) keep the list outside the vendor factory
// store: one "AA:BB:CC:DD" a line, the one last linked first (a file from
// before holds the one line it always had). The VRX Pro keeps stock's own,
// /factory/user_cfg.json (stock's bind writes it, and stock runs on it again
// after a flash back), read in the order stock_peer_order() gives.
//
// Every target looks for them the same way (radio/ar8030_link.cpp): the
// first named (BB_SET_AP_MAC), all of them candidates (BB_SET_CANDIDATES).
// The radio admits the named unit or any candidate - Open8030's DEV
// (src/dev.c ar_dev_idle_evaluate) as stock's - so whichever is on links,
// and identify_peer() reads which. Only a radio that refuses the list is
// pointed at one at a time, in turns (search_peer, search_window_ms).
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>
#include <fcntl.h>
#include <unistd.h>

namespace radio {
using Peer = std::array<uint8_t, 4>;
using Peers = std::vector<Peer>;
inline constexpr size_t kMaxPeers = 8;

inline bool valid_peer(const Peer& p) {
    return p != Peer{} && p != Peer{255,255,255,255};
}
inline std::optional<Peer> parse_peer(const char* text) {
    unsigned a,b,c,d; char extra;
    if (sscanf(text, "%2x:%2x:%2x:%2x %c", &a,&b,&c,&d,&extra) != 4) return {};
    Peer p{uint8_t(a),uint8_t(b),uint8_t(c),uint8_t(d)};
    return valid_peer(p) ? std::optional<Peer>(p) : std::nullopt;
}
// Turns: the search for a paired unit with no link, one at a time, on a radio
// that refused the candidate list. The one last linked, first in the list, goes first
// and comes back every other turn, the others in order between. A unit that
// is on links 0-2 s after it is named, and radio::kApRenameMs names it again
// within its turn, so turns need not outlast a boot (an Ascent Lite+ takes
// about 13 s from power to its radio): the last linked one, back from a
// battery swap, waits at most one other's 4 s turn once its radio is up,
// and another unit switched on in its place is reached within 8 s, not 20
// (33 s to a picture measured with the last one first for 20 s).
inline constexpr uint64_t kSearchFirstMs = 8000, kSearchTryMs = 8000, kSearchOtherMs = 4000;
// Which of n to look for on the search's step (0 from the link's loss).
inline size_t search_peer(size_t step, size_t n) {
    if (n < 2 || step % 2 == 0) return 0;
    return 1 + (step / 2) % (n - 1);
}
// How long the step's unit is looked for.
inline uint64_t search_window_ms(size_t step) { return step == 0 ? kSearchFirstMs : step % 2 ? kSearchOtherMs : kSearchTryMs; }
// Whether the search takes turns: only with more than one unit and the list
// refused (cand_rc: the last BB_SET_CANDIDATES's answer, 0 taken).
inline bool search_by_turns(size_t paired, int cand_rc) { return paired >= 2 && cand_rc != 0; }
// p first, then the others in their order, at most kMaxPeers.
inline Peers with_first(const Peers& list, const Peer& p) {
    Peers out{p};
    for (const auto& q : list)
        if (q != p && out.size() < kMaxPeers) out.push_back(q);
    return out;
}
inline Peers load_native_peers(const std::string& path) {
    Peers out;
    FILE* f = fopen(path.c_str(), "r");
    if (!f) return out;
    // Run 55: lines this load drops (malformed, duplicate, past the
    // cap) were silent, and the next save rewrites the file without
    // them - a paired unit vanished with no trace. Count and say so.
    int malformed = 0, duplicates = 0, over_cap = 0;
    char line[64];
    while (fgets(line, sizeof(line), f)) {
        if (line[0] == '\n' || line[0] == '\0') continue;
        const auto p = parse_peer(line);
        if (!p) { malformed++; continue; }
        if (std::find(out.begin(), out.end(), *p) != out.end()) { duplicates++; continue; }
        if (out.size() >= kMaxPeers) { over_cap++; continue; }
        out.push_back(*p);
    }
    fclose(f);
    if (malformed || duplicates || over_cap)
        printf("ar8030: pairing file %s: %d malformed line(s), %d duplicate(s), "
               "%d past the %zu-unit cap dropped (gone at the next save)\n",
               path.c_str(), malformed, duplicates, over_cap, kMaxPeers);
    return out;
}
inline bool save_native_peers(const std::string& path, const Peers& peers) {
    if (path.empty() || peers.empty()) return false;
    for (const auto& p : peers) if (!valid_peer(p)) return false;
    const auto tmp = path + ".new";
    const int fd = open(tmp.c_str(), O_CREAT|O_TRUNC|O_WRONLY|O_CLOEXEC|O_NOFOLLOW, 0600);
    if (fd < 0) return false;
    std::string text;
    for (size_t i = 0; i < peers.size() && i < kMaxPeers; i++) {
        char line[16];
        snprintf(line,sizeof(line),"%02X:%02X:%02X:%02X\n",peers[i][0],peers[i][1],peers[i][2],peers[i][3]);
        text += line;
    }
    bool ok = write(fd,text.data(),text.size())==ssize_t(text.size()) && fsync(fd)==0;
    if (close(fd)) ok=false;
    if (!ok || rename(tmp.c_str(),path.c_str())) { unlink(tmp.c_str()); return false; }
    const auto slash=path.find_last_of('/');
    const auto parent=slash==std::string::npos?".":path.substr(0,slash?slash:1);
    const int dir=open(parent.c_str(),O_RDONLY|O_DIRECTORY|O_CLOEXEC);
    if(dir<0)return false;
    ok=fsync(dir)==0; close(dir); return ok;
}
// Stock's list (the VRX Pro's), in the order named and pushed: the one last
// linked (last, as ar8030_last_peer holds it: 0xAABBCCDD) first, the others in
// stock's order. Invalid entries and repeats go; stock keeps up to 100
// (bb_mac_addr_0..99), and all of them stay candidates, as they always were
// here - not cut to kMaxPeers. An entry a --ap-index asked for (any but 0) is
// the only one: every unit of the list is admitted, so put first it was a
// preference, and another that was on linked all the same.
inline Peers stock_peer_order(const Peers& stock, unsigned last, int ap_index) {
    Peers list;
    for (const auto& q : stock)
        if (valid_peer(q) && std::find(list.begin(), list.end(), q) == list.end()) list.push_back(q);
    if (list.empty()) return list;
    std::optional<Peer> first;
    if (ap_index != 0) {
        // Its index in stock's list as given, repeats and all (bb_mac_addr_N);
        // one out of range (or negative) names none, and then none is linked
        // with: one unit was asked for, not any (load_stock_peers says so).
        if (ap_index > 0 && (size_t)ap_index < stock.size() && valid_peer(stock[(size_t)ap_index]))
            return {stock[(size_t)ap_index]};
        return {};
    } else if (last) {
        for (const auto& q : list)
            if ((((unsigned)q[0] << 24) | ((unsigned)q[1] << 16) | ((unsigned)q[2] << 8) | q[3]) == last) first = q;
    }
    if (first) std::stable_partition(list.begin(), list.end(), [&](const Peer& q) { return q == *first; });
    return list;
}
// The one last linked.
inline std::optional<Peer> load_native_peer(const std::string& path) {
    const auto list = load_native_peers(path);
    return list.empty() ? std::nullopt : std::optional<Peer>(list.front());
}
// Adds (or moves) peer to the front; the others stay.
inline bool save_native_peer(const std::string& path, const Peer& peer) {
    if (!valid_peer(peer)) return false;
    return save_native_peers(path, with_first(load_native_peers(path), peer));
}
// The air units a receiver.conf has settings for (sky_AABBCCDD_*): units it
// was paired with and linked to before it kept more than one.
inline Peers peers_in_settings(const std::string& all_text) {
    Peers out;
    size_t at = 0;
    while ((at = all_text.find("sky_", at)) != std::string::npos) {
        const bool line_start = at == 0 || all_text[at - 1] == '\n';
        if (line_start && at + 13 <= all_text.size() && all_text[at + 12] == '_') {
            const std::string hex = all_text.substr(at + 4, 8);
            const std::string mac = hex.substr(0,2)+":"+hex.substr(2,2)+":"+hex.substr(4,2)+":"+hex.substr(6,2);
            const auto p = parse_peer(mac.c_str());
            if (p && std::find(out.begin(), out.end(), *p) == out.end()) out.push_back(*p);
        }
        at += 4;
    }
    return out;
}
}
