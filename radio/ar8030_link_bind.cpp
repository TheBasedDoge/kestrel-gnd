// The AR8030 link's binding: pairing with an air unit, and which one it is
// (its key for its own settings).
#include "radio/ar8030_link_detail.hpp"
#include "radio/native_pairing.hpp"
#include "radio/link_recovery.hpp"
#include <algorithm>

#include <fcntl.h>

using namespace radio;

// Parse the paired air-unit MACs out of /factory/user_cfg.json. The file is a
// flat object holding "bb_mac_addr_N": [ "0xE5", "0xDA", "0x00", "0x08" ], the
// same values the stock firmware logged as candi_mac[N].
int ar_load_candidate_macs(bb_mac_t *out, int max) {
    FILE *f = fopen("/factory/user_cfg.json", "r");
    if (!f) return 0;
    // As much as save_paired_mac() reads: an entry as it writes one is ~95
    // bytes, and 8 KB held ~85 of the ring's 100 - the newest past that were
    // neither candidates nor paired to identify_peer().
    std::vector<char> buf(64 * 1024);
    size_t n = fread(buf.data(), 1, buf.size() - 1, f);
    // Run 55: a ring file past the buffer read as a shorter pairing
    // list with no trace - units past the cut looked unpaired.
    static bool said_truncated;
    if (n == buf.size() - 1 && !feof(f) && !said_truncated) {
        said_truncated = true;
        printf("ar8030: WARNING /factory/user_cfg.json is larger than %zu bytes - "
               "paired units past that are not seen\n", buf.size() - 1);
    }
    buf[n] = 0;
    fclose(f);

    int count = 0;
    char *p = buf.data();
    while (count < max && (p = strstr(p, "bb_mac_addr_")) != NULL) {
        char *lb = strchr(p, '[');
        if (!lb) break;
        char *rb = strchr(lb, ']');
        if (!rb) break;
        *rb = 0;
        unsigned vals[BB_MAC_LEN];
        int got = 0;
        char *q = lb + 1;
        while (got < BB_MAC_LEN) {
            char *hx = strstr(q, "0x");
            if (!hx) break;
            const unsigned v = (unsigned)strtoul(hx, &q, 16);
            // Run 55: "0x1E5" truncated to 0xE5 - a different unit.
            if (v > 0xFF) { got = -1; break; }
            vals[got++] = v;
        }
        *rb = ']';
        if (got == BB_MAC_LEN) {
            for (int i = 0; i < BB_MAC_LEN; i++)
                out[count].addr[i] = (uint8_t)vals[i];
            count++;
        }
        p = rb;
    }
    return count;
}


// --ar8030-ap-index: one unit of the list and no other, on every target, whatever
// is bound or linked later. Which one is settled once, by the list as it is at the
// start: a bind writes stock's ring, and a link-up reorders a native receiver's.
void Ar8030Link::settle_only(const radio::Peers& list) {
    if (ap_index == 0 || only_settled_) return;
    only_settled_ = true;
    const radio::Peers one = radio::stock_peer_order(list, 0, ap_index);
    if (!one.empty()) only_ = one.front();
    if (only_) printf("ar8030: --ar8030-ap-index %d: only %02X:%02X:%02X:%02X is linked with\n", ap_index, (*only_)[0], (*only_)[1], (*only_)[2], (*only_)[3]);
    else printf("ar8030: --ar8030-ap-index %d NAMES NO PAIRED UNIT (%zu in the list) - LINKING WITH NONE\n", ap_index, list.size());
}

// The VRX Pro's paired units: stock's list, `first` in front and named, or only
// the one --ar8030-ap-index asked for.
void Ar8030Link::load_stock_peers(unsigned first) {
    bb_mac_t macs[BB_CONFIG_MAX_SLOT_CANDIDATE];
    const int n = ar_load_candidate_macs(macs, BB_CONFIG_MAX_SLOT_CANDIDATE);
    radio::Peers stock;
    for (int i = 0; i < n; i++)
        stock.push_back({macs[i].addr[0], macs[i].addr[1], macs[i].addr[2], macs[i].addr[3]});
    settle_only(stock);
    if (ap_index == 0) peers_ = radio::stock_peer_order(stock, first, 0);
    else if (only_) peers_ = {*only_};
    else peers_.clear();
    peer_idx_ = 0;
}

// ---- binding ---------------------------------------------------------------
//
// Ask the radio to listen for an air unit announcing itself. bind_begin()
// opens the window, bind_step() polls it, bind_finish() closes it and - on
// success - writes the peer into /factory/user_cfg.json so the pairing is
// still there after a reboot.

bool Ar8030Link::bind_begin() {
    bb_dev_handle_t *dev = (bb_dev_handle_t *)bb_dev;
    if (!dev) {
        printf("ar8030: bind requested but the baseband is not open yet\n");
        return false;
    }
    // Stock reads the role first and uses it to decide what to write once a
    // peer is found: a DEV takes BB_SET_AP_MAC, an AP takes BB_SET_CANDIDATES.
    // Read it here rather than at the end, so a status failure aborts before
    // the radio is put into pairing mode.
    {
        bb_get_status_in_t sin;
        memset(&sin, 0, sizeof(sin));
        sin.user_bmp = 0;                       // stock passes 0 here
        bb_get_status_out_t sout;
        memset(&sout, 0, sizeof(sout));
        if (ar_ioctl(dev, BB_GET_STATUS, &sin, &sout) != 0) {
            printf("ar8030: bind aborted - BB_GET_STATUS failed\n");
            return false;
        }
        bind_role_ = sout.role;
        printf("ar8030: prepare pair start slot_bmp=0x%02x role=%s\n",
               1 << BB_SLOT_0, bind_role_ == BB_ROLE_AP ? "AP" : "DEV");
    }

    // Do NOT clear the candidate list or the pinned AP here.
    //
    // An earlier version did, on the theory that our short 22-byte
    // BB_SET_CANDIDATES struct had left garbage in the chip. That reasoning
    // was sound but the cure was worse: a bare-RPC pair window that skips
    // both clears pairs within seconds, every time, while kestrel with the
    // clears in place never caught anything across five attempts on real
    // hardware. Stock does not clear either. The likeliest reading is that
    // mac_num = 0 means "accept nobody" on this firmware rather than "accept
    // anybody", which turns the pair window into a window onto nothing.
    //
    // Set KESTREL_BIND_CLEAR=1 to put the clears back for comparison.
    const char *doclear = getenv("KESTREL_BIND_CLEAR");
    if (doclear && doclear[0] == '1') {
        bb_conf_candidates_t none;
        memset(&none, 0, sizeof(none));
        none.slot    = BB_SLOT_0;
        none.mac_num = 0;
        printf("ar8030: clear candidates for bind -> %d\n",
               ar_ioctl(dev, BB_SET_CANDIDATES, &none, NULL));
        bb_set_ap_mac_t clear;
        memset(&clear, 0, sizeof(clear));
        printf("ar8030: clear AP MAC for bind -> %d\n",
               ar_ioctl(dev, BB_SET_AP_MAC, &clear, NULL));
    }

    memset(bind_seen_, 0, sizeof(bind_seen_));
    memset(bind_seen_n_, 0, sizeof(bind_seen_n_));
    {
        const uint64_t t = now_ms();
        bind_had_data_ = (last_ctrl_ms && t - last_ctrl_ms < 3000) ||
                         (last_data_ms && t - last_data_ms < 3000);
        if (bind_had_data_)
            printf("ar8030: an air unit is already talking - binding anyway "
                   "(a second unit); traffic will not stop this window\n");
    }
    // Start the idle-read counter fresh. An unbound goggle has usually been
    // sitting at "no video" for a long time already, so without this the
    // teardown timer could be one read away from firing when the window ends.
    read_timeouts = 0;

    bb_set_pair_mode_t pm;
    memset(&pm, 0, sizeof(pm));
    pm.start = 1;
    pm.slot_bmp = (1 << BB_SLOT_0);
    int r = ar_ioctl(dev, BB_SET_PAIR_MODE, &pm, NULL);
    printf("ar8030: BB_SET_PAIR_MODE(start) -> %d\n", r);
    if (r != 0) return false;

    printf("ar8030: BINDING - hold the air unit's bind button until its LED turns\n"
           "        RED, which is its pairing mode (%ds to do it)\n",
           kBindWindowS);
    bind_started_ms_   = now_ms();
    bind_next_poll_ms_ = bind_started_ms_ + 500;
    bind_done_ms_      = 0;
    bind_secs_left.store(kBindWindowS);
    bind_state.store(gnd::BIND_RUNNING);
    return true;
}

void Ar8030Link::bind_finish(bool ok, const uint8_t peer[4], bool cancelled) {
    bb_dev_handle_t *dev = (bb_dev_handle_t *)bb_dev;
    if (dev) {
        bb_set_pair_mode_t pm;
        memset(&pm, 0, sizeof(pm));
        pm.start = 0;
        pm.slot_bmp = (1 << BB_SLOT_0);
        printf("ar8030: BB_SET_PAIR_MODE(stop) -> %d\n",
               ar_ioctl(dev, BB_SET_PAIR_MODE, &pm, NULL));
    }
    bind_done_ms_ = now_ms();
    bind_secs_left.store(0);
    // The window held the link off: the time without one starts again here.
    // try_next_peer() stood still meanwhile, and with its old start it moved
    // on from the unit just bound at once (8 s before that one was named
    // again); a link lost at the window's start was "12 s ago" and reopened
    // the socket right after the bind.
    peer_try_ms_ = bind_done_ms_;
    peer_step_ = 0;
    if (link_lost_ms_) link_lost_ms_ = bind_done_ms_;

    if (cancelled) {
        // The user's own doing, not an outcome: nothing to report and nothing
        // to hold on screen. Straight back to idle, window closed.
        bind_peer.store(0);
        bind_state.store(gnd::BIND_IDLE);
        bind_done_ms_ = 0;
        report_link_status();
        return;
    }

    if (ok && peer) {
        bind_peer.store(((unsigned)peer[0] << 24) | ((unsigned)peer[1] << 16) |
                        ((unsigned)peer[2] << 8)  |  (unsigned)peer[3]);
        bind_state.store(gnd::BIND_OK);

        // Program the peer the way stock does, which depends on which side we
        // are. A DEV is told the one AP to associate with; an AP is given a
        // candidate list of DEVs allowed to join it. The goggle is always the
        // DEV, but the branch costs nothing and documents the asymmetry.
        if (dev && bind_role_ != BB_ROLE_AP && ap_index != 0 && !session_peer_ && !paired_unit(peer)) {
            printf("ar8030: BOUND, BUT NOT LINKED WITH: --ar8030-ap-index %d keeps to %s\n", ap_index,
                   peers_.empty() ? "none" : unit_key(peers_.front().data()).c_str());
            bb_set_ap_mac_t ap;                    // the one named again: a bind leaves its own
            memset(&ap, 0, sizeof(ap));
            if (!peers_.empty()) memcpy(ap.mac.addr, peers_.front().data(), BB_MAC_LEN);
            ar_ioctl(dev, BB_SET_AP_MAC, &ap, NULL);
        } else if (dev) {
            if (bind_role_ == BB_ROLE_AP) {
                bb_conf_candidates_t cand;
                memset(&cand, 0, sizeof(cand));
                cand.slot    = BB_SLOT_0;
                cand.mac_num = 1;
                memcpy(cand.mac_tab[0].addr, peer, BB_MAC_LEN);
                printf("ar8030: BB_SET_CANDIDATES(peer) -> %d\n",
                       ar_ioctl(dev, BB_SET_CANDIDATES, &cand, NULL));
            } else {
                bb_set_ap_mac_t ap;
                memset(&ap, 0, sizeof(ap));
                memcpy(ap.mac.addr, peer, BB_MAC_LEN);
                printf("ar8030: BB_SET_AP_MAC(%02X:%02X:%02X:%02X) -> %d\n",
                       peer[0], peer[1], peer[2], peer[3],
                       ar_ioctl(dev, BB_SET_AP_MAC, &ap, NULL));
            }
        }

        const bool saved = save_paired_mac(peer);
        if (saved)
            printf("ar8030: bound peer saved\n");
        else
            printf("ar8030: WARNING could not save the bind - it will be lost on reboot\n");
        // The unit just bound joins the list the radio admits, first: named
        // alone above, it was no candidate, and once another unit had linked
        // (identify_peer names that one) it could not link until the next
        // connect - up to the 40 s lost-link reopen. A native receiver's list
        // has it first already (save_paired_mac); the VRX Pro's is stock's
        // file, just written, read again with it first (a ring without it -
        // not saved - keeps the old list, and the bound unit is named first
        // for the session all the same).
        if (bind_role_ != BB_ROLE_AP && !session_peer_) {
            if (!native_sdio_) {
                const unsigned b = ((unsigned)peer[0] << 24) | ((unsigned)peer[1] << 16) |
                                   ((unsigned)peer[2] << 8) | (unsigned)peer[3];
                load_stock_peers(b);
                const radio::Peer bp{peer[0], peer[1], peer[2], peer[3]};
                if (ap_index == 0 && std::find(peers_.begin(), peers_.end(), bp) == peers_.end()) peers_.insert(peers_.begin(), bp);
            }
            push_candidates("bind");
        }
    } else {
        bind_peer.store(0);
        bind_state.store(gnd::BIND_FAILED);
        printf("ar8030: binding timed out after %ds - no air unit answered.\n"
               "        The air unit only announces itself in ITS pairing mode:\n"
               "        hold its bind button until the LED turns RED, then retry.\n",
               kBindWindowS);
    }
    report_link_status();
}

void Ar8030Link::bind_step() {
    const uint64_t now = now_ms();
    int st = bind_state.load();

    // Let a finished result sit on screen a few seconds, then clear it.
    if ((st == gnd::BIND_OK || st == gnd::BIND_FAILED || st == gnd::BIND_LINKED) && bind_done_ms_ &&
        now - bind_done_ms_ > (uint64_t)kBindResultHoldMs) {
        bind_state.store(gnd::BIND_IDLE);
        bind_done_ms_ = 0;
        st = gnd::BIND_IDLE;
    }

    // A request parked by the menu or the front-panel button.
    if (bind_request.exchange(0) == 1) {
        if (st == gnd::BIND_RUNNING) {
            // Pressing again while a window is open cancels it. With a
            // two-minute window there has to be a way out other than waiting
            // it out or pulling the power.
            printf("ar8030: bind cancelled by a second press\n");
            bind_finish(false, NULL, true);
            return;
        }
        if (!bind_begin()) {
            bind_state.store(gnd::BIND_FAILED);
            bind_done_ms_ = now;
        }
        return;
    }

    if (bind_state.load() != gnd::BIND_RUNNING) return;

    // NOT "close the window when data arrives". That was tried and it cannot
    // work: BB_SET_PAIR_MODE suspends normal association at the radio, so a
    // known air unit does not link and no data flows for as long as the
    // window is open. Confirmed on hardware - the link only comes up once
    // binding is cancelled. Any rule keyed to traffic is dead code here.
    //
    // What the window costs is therefore a paused link, which is why the
    // caption says so and why a second press cancels.

    int elapsed = (int)((now - bind_started_ms_) / 1000);
    int left = kBindWindowS - elapsed;
    if (left < 0) left = 0;
    // Repaint when the displayed second changes. The OSD renders on frame
    // arrival, and during a bind there is by definition no video yet, so
    // without this the countdown would freeze at 30 on screen.
    bind_secs_left.store(left);

    // Stock polls every 20ms. We poll as often as the RX loop comes round,
    // capped at that rate; the stability rule below is what matters, not the
    // exact cadence.
    if (now < bind_next_poll_ms_) return;
    bind_next_poll_ms_ = now + 20;

    bb_dev_handle_t *dev = (bb_dev_handle_t *)bb_dev;
    if (dev) {
        // in = NULL: the daemon's length table gives BB_GET_PAIR_RESULT an
        // input length of 0, and stock passes a null input pointer. out is
        // 164 bytes; the struct is now exactly that (see bb_client.h), but
        // the oversized buffer stays as belt and braces against a daemon that
        // writes more than its table claims.
        alignas(8) uint8_t pr_buf[256];
        memset(pr_buf, 0, sizeof(pr_buf));
        bb_get_pair_out_t& pr = *reinterpret_cast<bb_get_pair_out_t*>(pr_buf);
        if (ar_ioctl(dev, BB_GET_PAIR_RESULT, NULL, pr_buf) == 0 && pr.slot_bmp) {
            // Stock does not accept the first MAC it sees. It requires the
            // same address to come back unchanged 11 polls running, and
            // restarts the count whenever it changes. Early in a window the
            // radio reports addresses that then vanish, so taking the first
            // one binds to noise.
            for (int i = 0; i < BB_SLOT_MAX; i++) {
                if (!(pr.slot_bmp & (1 << i))) continue;
                if (memcmp(bind_seen_[i], pr.peer_mac[i].addr, BB_MAC_LEN) != 0) {
                    memcpy(bind_seen_[i], pr.peer_mac[i].addr, BB_MAC_LEN);
                    bind_seen_n_[i] = 1;
                    // Log the first sighting of any address. When a bind
                    // fails this separates "the radio heard nothing" from
                    // "the radio heard something and we rejected it", which
                    // are entirely different bugs.
                    printf("ar8030: bind sees slot%d %02X:%02X:%02X:%02X\n", i,
                           bind_seen_[i][0], bind_seen_[i][1],
                           bind_seen_[i][2], bind_seen_[i][3]);
                } else if (bind_seen_n_[i] < 1000) {
                    bind_seen_n_[i]++;
                }
            }
            const int slot = BB_SLOT_0;
            if (bind_seen_n_[slot] > kBindStableReads) {
                printf("ar8030: BOUND! slot_bmp=0x%02x peer=%02X:%02X:%02X:%02X"
                       " (stable over %d reads)\n",
                       pr.slot_bmp, bind_seen_[slot][0], bind_seen_[slot][1],
                       bind_seen_[slot][2], bind_seen_[slot][3],
                       bind_seen_n_[slot]);
                bind_finish(true, bind_seen_[slot]);
                return;
            }
        }
    }
    if (left <= 0) bind_finish(false, NULL);
}

// Write the bound air unit into /factory/user_cfg.json, the way stock does.
//
// Stock's save_ap_candidate() keeps a 100-entry RING, not a single peer:
// "bb_mac_addr_0".."bb_mac_addr_99", each a JSON array of four "0xNN" strings,
// with "save_candidate_position" holding the next slot to write and advancing
// (pos + 1) % 100. A MAC already present anywhere in the ring is left alone
// rather than rewritten - that is why re-binding the same air unit does not
// churn the file. Matching this matters because the whole ring is what gets
// pushed back to the radio as the candidate list.
//
// There is no JSON library here, so the file is parsed with string scans and
// rewritten whole. Unknown keys are not preserved; the stock file has only
// these three, and inventing others would be worse than dropping them.
bool Ar8030Link::save_paired_mac(const uint8_t mac[4]) {
    if (native_sdio_ && ap_index != 0 && !session_peer_)      // the list on disk, not the one unit in use
        return radio::save_native_peer(pairing_file_, radio::Peer{mac[0], mac[1], mac[2], mac[3]});
    if (native_sdio_) {
        remember_peer(mac);
        return session_peer_ || radio::save_native_peers(pairing_file_, peers_);
    }
    static const char *kPath = "/factory/user_cfg.json";
    static const char *kTmp  = "/factory/.user_cfg.json.new";
    static const int   kRing = 100;

    int     pwr_cal = 0, save_pos = 0;
    uint8_t ring[kRing][BB_MAC_LEN];
    bool    have[kRing];
    memset(ring, 0, sizeof(ring));
    memset(have, 0, sizeof(have));

    if (FILE *f = fopen(kPath, "r")) {
        std::vector<char> buf(64 * 1024);
        size_t n = fread(buf.data(), 1, buf.size() - 1, f);
        const bool truncated = n == buf.size() - 1 && !feof(f);
        buf[n] = 0;
        fclose(f);
        // Run 55: rewriting from a truncated read drops every ring
        // entry past the cut. Refuse; the bind stands in the radio.
        if (truncated) {
            printf("ar8030: %s is larger than %zu bytes - not rewriting it from a "
                   "partial read; the bind will be lost on reboot\n", kPath, buf.size() - 1);
            return false;
        }
        const char *b = buf.data();
        if (const char *p = strstr(b, "\"gnd_power_cal_dbm\""))
            if (const char *c = strchr(p, ':')) pwr_cal = atoi(c + 1);
        if (const char *p = strstr(b, "\"save_candidate_position\""))
            if (const char *c = strchr(p, ':')) save_pos = atoi(c + 1);
        for (int i = 0; i < kRing; i++) {
            char key[32];
            snprintf(key, sizeof(key), "\"bb_mac_addr_%d\"", i);
            const char *p = strstr(b, key);
            if (!p) continue;
            const char *q = strchr(p, '[');
            if (!q) continue;
            // Stop at the closing bracket so a short array cannot run on into
            // the next entry and silently borrow its bytes.
            const char *endq = strchr(q, ']');
            int got = 0;
            while (q && got < BB_MAC_LEN) {
                const char *hx = strstr(q, "0x");
                if (!hx || (endq && hx > endq)) break;
                char *end = NULL;
                const unsigned long v = strtoul(hx, &end, 16);
                if (v > 0xFF) break;   // run 55: not a byte; entry dropped, not truncated
                ring[i][got++] = (uint8_t)v;
                q = end;
            }
            have[i] = (got == BB_MAC_LEN);
        }
    } else if (errno != ENOENT) {
        // Run 55: an existing ring that could not be read was treated
        // as empty and overwritten with the one new peer - every
        // earlier pairing gone. Refuse instead.
        printf("ar8030: cannot read %s (%s) - not overwriting the pairing ring; "
               "the bind will be lost on reboot\n", kPath, strerror(errno));
        return false;
    }

    // Already known? Stock says "mac same, not need save." and leaves the file
    // untouched, so re-binding the same air unit is a no-op on disk.
    for (int i = 0; i < kRing; i++)
        if (have[i] && memcmp(ring[i], mac, BB_MAC_LEN) == 0) {
            printf("ar8030: %02X:%02X:%02X:%02X already saved (slot %d)\n",
                   mac[0], mac[1], mac[2], mac[3], i);
            return true;
        }

    if (save_pos < 0 || save_pos >= kRing) save_pos = 0;
    memcpy(ring[save_pos], mac, BB_MAC_LEN);
    have[save_pos] = true;
    int next_pos = (save_pos + 1) % kRing;

    mkdir("/factory", 0755);          // harmless if it is already there
    FILE *f = fopen(kTmp, "w");
    if (!f) {
        printf("ar8030: cannot write %s: %s\n", kTmp, strerror(errno));
        return false;
    }
    fprintf(f, "{\n    \"gnd_power_cal_dbm\": %d,\n"
               "    \"save_candidate_position\": %d", pwr_cal, next_pos);
    for (int i = 0; i < kRing; i++) {
        if (!have[i]) continue;
        fprintf(f, ",\n    \"bb_mac_addr_%d\": [\n"
                   "        \"0x%02X\",\n        \"0x%02X\",\n"
                   "        \"0x%02X\",\n        \"0x%02X\"\n    ]",
                i, ring[i][0], ring[i][1], ring[i][2], ring[i][3]);
    }
    fprintf(f, "\n}\n");
    fchmod(fileno(f), 0600);          // stock ships it owner-only
    // The identity file is the one thing that must never end up truncated, so
    // it is written beside the original and moved over it only once complete.
    bool ok = (fflush(f) == 0) && (fsync(fileno(f)) == 0);
    fclose(f);
    if (!ok || rename(kTmp, kPath) != 0) {
        printf("ar8030: cannot replace %s: %s\n", kPath, strerror(errno));
        unlink(kTmp);
        return false;
    }
    // The move on disk too: its directory synced. Stock sync()s, which here
    // (the radio thread) waited for every file being written - a recording
    // on the card too.
    const int dfd = open("/factory", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dfd >= 0) { fsync(dfd); close(dfd); }
    printf("ar8030: saved %02X:%02X:%02X:%02X at ring slot %d (next %d)\n",
           mac[0], mac[1], mac[2], mac[3], save_pos, next_pos);
    return true;
}



// ---- which air unit: the key of its own settings ---------------------------
//
// Keyed by the AP MAC we associate with, so a second paired VTX keeps its own
// settings. The MAC is known from /factory/user_cfg.json before the link is up,
// which is what we need: the SET_CONFIG frames go out during the handshake.
std::string Ar8030Link::unit_key(unsigned mac) {
    char buf[32];
    snprintf(buf, sizeof(buf), "sky_%08X", mac);
    return buf;
}
void Ar8030Link::set_sky_key_from_mac(const uint8_t mac[4]) { sky_cfg_key = unit_key(mac); }

void Ar8030Link::remember_peer(const uint8_t mac[4]) {
    peers_ = radio::with_first(peers_, radio::Peer{mac[0], mac[1], mac[2], mac[3]});
    peer_idx_ = 0;
}

// What is still queued was asked for the last unit, not the next one: held while
// there is no link (or sent and awaiting its ack, which would go out again), it
// went to whichever unit linked next, over what that one's own settings say. The
// settings that are the goggle's and not a unit's (the bitrate, the strips, the
// link profile...) are none lost: each goes to the new unit when it has said
// what it takes (note_air_announce, its info).
void Ar8030Link::drop_unit_settings() {
    size_t n = settings_q_.size() + (sky_ack_.field >= 0);
    {
        std::lock_guard<std::mutex> lk(pending_mtx);
        n += pending_settings.size();
        pending_settings.clear();
    }
    settings_q_.clear();
    region_q_lists_.clear();             // the work channel lists queued with them
    sky_ack_ = SkyAckWait();
    sky_resend_sends_ = 0;
    if (pending_mode_index.exchange(-1) >= 0) n++;
    remode_after_angle_ = false;
    region_due = true;                   // AUTO's list, for the unit that is on
    if (n) printf("ar8030: %zu settings still queued for the unit before - dropped\n", n);
    // The command line's own are for whichever unit is flown.
    if (air_bw >= 0) request_setting(CAM_BW, air_bw);
    if (standby_mode >= 0) request_setting(CAM_STANDBY, standby_mode);
}

// The key of the paired unit that is on the link; empty where it is not to be
// had: the radio names none, or a placeholder (Open8030's 66:00:00:00), or does
// not answer, and more than one is paired - with one paired it is that one, the
// radio admits no other - or it names one that is not on the list. False: no link.
bool Ar8030Link::unit_on_link(std::string* key, uint8_t* mac, bool* answered) {
    if (answered) *answered = false;
    bb_dev_handle_t *dev = (bb_dev_handle_t *)bb_dev;
    if (!dev) return false;
    bb_get_status_in_t in;
    memset(&in, 0, sizeof(in));
    in.user_bmp = 0x03FF;
    bb_get_status_out_t st;
    int r = -1;
    for (int i = 0; i < 3 && r != 0; i++) {
        memset(&st, 0, sizeof(st));
        r = ar_ioctl(dev, BB_GET_STATUS, &in, &st);
    }
    if (answered) *answered = r == 0;
    if (r == 0 && (st.role != BB_ROLE_DEV || st.link_status[0].state != 2)) return false;
    if (r != 0 && link_state_.load() != 2) return false;
    const uint8_t *p = st.link_status[0].peer_mac.addr;
    if (r != 0 || !paired_unit(p)) {
        const bool placeholder = r != 0 || !radio::valid_peer({p[0], p[1], p[2], p[3]}) || (!p[1] && !p[2] && !p[3]);
        if (peers_.size() != 1 || !placeholder) { key->clear(); return true; }
        p = peers_.front().data();
    }
    *key = unit_key(p);
    if (mac) memcpy(mac, p, BB_MAC_LEN);
    return true;
}

// One it may link with: of the list, or the only one asked for (--ar8030-ap-index).
bool Ar8030Link::paired_unit(const uint8_t* mac) {
    if (!radio::valid_peer({mac[0], mac[1], mac[2], mac[3]})) return false;
    for (const auto& q : peers_) if (memcmp(q.data(), mac, BB_MAC_LEN) == 0) return true;
    return false;
}

// The link went down and is back within a bandwidth change's grace, as the radios
// re-forming it do - and as another drone can. The one it was, by the radio's own
// word: then all that was learnt still holds. Anyone else, or no one named: a new link.
bool Ar8030Link::same_unit_back() {
    const unsigned downs = link_downs_.load();
    std::string on;
    if (sky_cfg_key.empty() || !unit_known_ || !unit_on_link(&on) || on != sky_cfg_key) {
        printf("ar8030: the link re-formed, and NOT KNOWN TO BE WITH THE SAME UNIT (%s, was %s) - taken as a new one\n",
               on.empty() ? "not named" : on.c_str(), sky_cfg_key.empty() ? "not named" : sky_cfg_key.c_str());
        std::lock_guard<bus::PiMutex> g(link_state_mtx_);
        linked_peer_.store(0);
        return false;
    }
    unit_downs_ = downs;
    return true;
}

bool Ar8030Link::hs_unit_still_on() {
    std::string on;
    return !drop_unseen() && unit_on_link(&on) && !on.empty() && on == sky_cfg_key;
}

// Turns, on a radio that refused the candidate list (push_candidates): it then
// looks for one AP at a time, so with more than one unit paired and none
// linked they are named in radio::search_peer()'s order. A unit that is on
// links within a few seconds of being named (a lost link came back in
// 2.7-9.2 s, a reopen in ~3 s), and the one that links goes to the front
// (identify_peer()). With the list taken there are no turns: whichever unit
// is on links (radio/native_pairing.hpp). The same on every target.
void Ar8030Link::try_next_peer(uint64_t now, int link_state) {
    bb_dev_handle_t *dev = (bb_dev_handle_t *)bb_dev;
    if (session_peer_ || peers_.empty() || !dev || link_state == 2 || bind_busy()) return;
    if (!peer_try_ms_) { peer_try_ms_ = now; peer_step_ = 0; return; }
    // The list taken: nothing to turn between, nor to name again.
    if (cand_rc_ == 0) return;
    if (ap_named_ms_ < peer_try_ms_) ap_named_ms_ = peer_try_ms_;
    const uint64_t window = radio::search_by_turns(peers_.size(), cand_rc_) ? radio::search_window_ms(peer_step_) : UINT64_MAX;
    if (now - peer_try_ms_ < window) {
        // The same unit, named again (radio::kApRenameMs). Not while the
        // link is forming (state 1). Also with no reading yet (-1): after a
        // reopen the state stays unknown until the link comes, and the unit
        // waited up to 3 s unnamed.
        if (link_state != 1 && now - ap_named_ms_ >= radio::kApRenameMs) {
            ap_named_ms_ = now;
            const radio::Peer& p = *peer();
            bb_set_ap_mac_t ap;
            memset(&ap, 0, sizeof(ap));
            memcpy(ap.mac.addr, p.data(), BB_MAC_LEN);
            printf("ar8030: no link with %02X:%02X:%02X:%02X for %llu ms - naming it again: BB_SET_AP_MAC -> %d\n",
                   p[0], p[1], p[2], p[3], (unsigned long long)(now - peer_try_ms_),
                   ar_ioctl(dev, BB_SET_AP_MAC, &ap, NULL));
        }
        return;
    }
    peer_try_ms_ = now;
    ap_named_ms_ = now;
    const radio::Peer from = *peer();
    peer_idx_ = radio::search_peer(++peer_step_, peers_.size());
    const radio::Peer& to = *peer();
    drop_unit_settings();
    set_sky_key_from_mac(to.data());
    load_sky_link();
    apply_tx_power(tx_power_mw);
    bb_set_ap_mac_t ap;
    memset(&ap, 0, sizeof(ap));
    memcpy(ap.mac.addr, to.data(), BB_MAC_LEN);
    printf("ar8030: no link with %02X:%02X:%02X:%02X in %llu s - looking for %02X:%02X:%02X:%02X: BB_SET_AP_MAC -> %d\n",
           from[0], from[1], from[2], from[3], (unsigned long long)(window / 1000), to[0], to[1], to[2], to[3],
           ar_ioctl(dev, BB_SET_AP_MAC, &ap, NULL));
    push_candidates("turn");   // not taken at connect (radio not ready): again, each turn
}

// The per-air settings key and the AP MAC follow the unit that answered, read
// from the link status at the handshake (before the camera config goes out).
// The key chosen at start is a guess from the pairing list.
// Who is on the link has just been read, at this many drops, and was not known or
// was another. What was learnt before that, and what is queued, may be anyone's: a
// unit that spoke and went before it was ever read, with no event, is not told from
// the one that is on now, even where that is the one that was expected.
void Ar8030Link::unit_first_read(unsigned downs) {
    flush_link();
    forget_air_unit();
    unit_known_ = true;
    unit_downs_ = downs;
}

void Ar8030Link::identify_peer() {
    std::string key;
    uint8_t p[BB_MAC_LEN];
    const unsigned downs = link_downs_.load();
    const bool again = unit_read();          // on this link already
    if (!unit_on_link(&key, p)) return;      // no link (yet): the key stays the guess it was
    if (again && key != sky_cfg_key)
        // Another one than was read on this link before, and no drop was seen.
        printf("ar8030: ANOTHER UNIT THAN WAS READ ON THIS LINK (%s, was %s) - what is queued is thrown away\n",
               key.empty() ? "not named" : key.c_str(), sky_cfg_key.empty() ? "not named" : sky_cfg_key.c_str());
    if (!again || key != sky_cfg_key) unit_first_read(downs);
    if (key.empty()) {
        // Some paired unit, and not told which. No one's settings are its: not
        // the last one's camera and power, nor what was queued for that one,
        // and nothing learnt here goes on anybody's record.
        if (!sky_cfg_key.empty() || !unit_unnamed_)
            printf("ar8030: LINKED TO A PAIRED UNIT THE RADIO DOES NOT NAME (%zu paired) - no unit's own settings are used\n", peers_.size());
        if (!unit_unnamed_) polled_peer_seen_ = 0;
        unit_unnamed_ = true;
        paired_count_.store(std::max(1, (int)peers_.size()));
        linked_unnamed_.store(true);
        if (sky_cfg_key.empty() && again) return;
        fc_out_.new_session();
        drop_unit_settings();
        sky_cfg_key.clear();
        load_sky_link();
        apply_tx_power(tx_power_mw);
        return;
    }
    unit_unnamed_ = false;
    linked_unnamed_.store(false);
    // Any paired unit that is on links, not the one last flown only: which one
    // it is has to be plain, in the log and to the pilot (gnd::RadioState).
    const unsigned mac = ((unsigned)p[0] << 24) | ((unsigned)p[1] << 16) | ((unsigned)p[2] << 8) | p[3];
    if (linked_peer_.load() != mac) {
        const unsigned last = (unsigned)settings_.get(radio::setting::ar8030_last_peer);
        const int count = std::max(1, (int)peers_.size());
        paired_count_.store(count);
        linked_other_.store(last && last != mac);
        linked_peer_.store(mac);
        printf("ar8030: LINKED TO %02X:%02X:%02X:%02X, %s (%d paired)\n", p[0], p[1], p[2], p[3],
               !last ? "the first one" : last == mac ? "the unit linked last" : "NOT THE UNIT LINKED LAST", count);
    }
    if (native_sdio_ && !session_peer_ && (peers_.empty() || memcmp(peers_.front().data(), p, BB_MAC_LEN))) {
        remember_peer(p);
        if (!radio::save_native_peers(pairing_file_, peers_))
            printf("ar8030: WARNING could not save the pairing order to %s - "
                   "the last-linked unit may not lead next boot\n", pairing_file_.c_str());
    }
    settings_.set(radio::setting::ar8030_last_peer, (int)(((unsigned)p[0] << 24) | ((unsigned)p[1] << 16) | ((unsigned)p[2] << 8) | p[3]));
    if (sky_cfg_key == key) {
        // Its own power, on a link of its own: what runs may be a pick that another
        // unit took in between (save_sky_link).
        if (!again) {
            const int was = tx_power_mw;
            load_sky_link();
            if (tx_power_mw != was) apply_tx_power(tx_power_mw);
        }
        save_unit_record();
        return;
    }
    // Another aircraft: its FC screen starts over (belt and braces: its
    // link-up has started a session already).
    if (!sky_cfg_key.empty()) fc_out_.new_session();
    printf("ar8030: settings key %s -> %s\n", sky_cfg_key.empty() ? "(none)" : sky_cfg_key.c_str(), key.c_str());
    // As at a turn: with the candidate list taken there are no turns, and
    // another unit is first seen here.
    drop_unit_settings();
    sky_cfg_key = key;
    load_sky_link();
    apply_tx_power(tx_power_mw);
    bb_set_ap_mac_t ap;
    memset(&ap, 0, sizeof(ap));
    memcpy(ap.mac.addr, p, BB_MAC_LEN);
    printf("ar8030: BB_SET_AP_MAC(%02X:%02X:%02X:%02X) -> %d\n", p[0], p[1], p[2], p[3],
           ar_ioctl((bb_dev_handle_t *)bb_dev, BB_SET_AP_MAC, &ap, NULL));
    save_unit_record();
}
