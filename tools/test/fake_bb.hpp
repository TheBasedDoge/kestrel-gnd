#pragma once
// ar_libre's client library with no radio behind it: every call the link part
// makes of it (radio/ar8030_link_*.cpp), answered from memory. A test that
// includes this links kg_radio as the goggles do; the real library beside it is
// not reached.
//
// The radio: a link state the test sets, the requests it was sent, the TDD frame
// it runs. The air unit behind it: hears a control frame only while linked, acks
// it, and says what it is - kestrel-air or the stock app - at each link-up and
// twice a second (in place of the tag on each of its video headers).
#include "radio/ar8030_sky.hpp"
#include "radio/bb_client.h"
#include "radio/frame_clock.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

struct FakeBb {
    struct Request { uint64_t ms; uint32_t code; uint8_t first; int state; };   // state: the link's then
    struct Command { uint64_t ms; uint8_t cmd; uint8_t seq; std::vector<uint8_t> payload; int state; int unit; };

    std::mutex m;
    std::condition_variable cv;
    std::map<int, std::deque<std::vector<uint8_t>>> rx;        // by port: to be read
    std::map<int, std::pair<bb_event_callback, void*>> events;
    std::vector<Request> requests;
    std::vector<Command> commands;                             // every one written, heard or not
    // Called for each command written, before its ack, no lock held.
    std::function<void(const Command&)> on_command;
    // Called for each time the radio is asked for its state, before the answer, no
    // lock held.
    std::function<void()> on_status;
    // Called as a read of the video is about to give one, no lock held.
    std::function<void()> on_video;

    std::atomic<int>  state{0};          // 0 not linked, 1 connecting, 2 linked
    std::atomic<int>  unit{0};           // which air unit is on the link: counts link-ups
    std::atomic<bool> kestrel{true};     // the kind of the next one to link
    std::atomic<bool> says{true};        // it says what it is (stock does in some states only)
    std::atomic<bool> acks{true};
    std::atomic<int>  no_ack{-1};        // ...but not this command
    std::atomic<bool> refuse_next{false};   // the radio does not take the next command written
    std::atomic<int>  frame{0};          // the TDD frame it runs: every link starts on 0
    std::atomic<bool> frame_moves{true}; // a SET 16 changes it
    std::atomic<int>  frame_rc{0};       // what a SET 16 answers
    std::atomic<int>  opens{0};          // bring-ups
    std::atomic<bool> held{false};       // nothing is read while it is: what comes in queues
    std::atomic<bool> events_on{true};   // off: a library that tells of no link change
    std::atomic<int>  slow_ms{0};        // what a read of the control socket takes
    std::atomic<uint64_t> live_until{0}; // till then there is always more video to read
    std::atomic<int> big_left{0};        // ...so many bytes of it first, before what is queued
    std::atomic<bool> found{false};      // a unit is in pairing mode: `bindable`
    uint8_t bindable[4] = {0x55, 0x66, 0x77, 0x88};
    // Set: only this thread is told the link's state and who is on now, the others what
    // was (`was`, was_state), as an answer they asked for a little earlier would.
    std::optional<std::thread::id> told_now;
    std::atomic<int> no_status{0};       // so many of its asks who is on are not answered
    uint8_t was[4] = {};
    int was_state = 2;
    std::vector<uint8_t> ap;             // the one named last (BB_SET_AP_MAC)
    std::vector<uint8_t> candidates;     // ...and the list it admits
    uint64_t said_ms = 0;                // its version message, last
    uint8_t peer[4] = {0xA1, 0xB2, 0xC3, 0xD4};

    static uint64_t ms() {
        return (uint64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    void to_goggles(int port, std::vector<uint8_t> b) {
        std::lock_guard<std::mutex> g(m);
        rx[port].push_back(std::move(b));
        cv.notify_all();
    }
    // The link's state changes: the event, as the chip pushes it, on this thread.
    void link(int to) {
        std::pair<bb_event_callback, void*> cb{};
        const int from = state.exchange(to);
        uint8_t p[32] = {0, (uint8_t)to, (uint8_t)from};
        {
            std::lock_guard<std::mutex> g(m);
            if (to == 2) { unit++; frame = 0; said_ms = 0; }
            // (What is queued stays: the library keeps it for the reader.)
            memcpy(p + 4, peer, 4);
            if (events_on && events.count(BB_EVENT_LINK_STATE)) cb = events[BB_EVENT_LINK_STATE];
        }
        if (cb.first) cb.first(p, cb.second);
    }
    // The step to another bandwidth, as the chip pushes it: the radios re-form the
    // link right after.
    void bandwidth(uint8_t to, uint8_t from) {
        std::pair<bb_event_callback, void*> cb{};
        uint8_t p[32] = {0, 0, to, from};
        { std::lock_guard<std::mutex> g(m); if (events.count((bb_event_e)12)) cb = events[(bb_event_e)12]; }
        if (cb.first) cb.first(p, cb.second);
    }
    // Its version message (cmd 0x04), as each kind sends it.
    std::vector<uint8_t> version() const {
        uint8_t v[14] = {};
        if (kestrel) { v[0] = 'K'; v[1] = 'A'; v[2] = 1; v[3] = 0; }
        else { v[0] = 0x12; v[1] = 0x34; }
        return sky::Proto().build(0x04, v, sizeof v);
    }
    // One picture's header (docs/protocol.md) with nothing behind it: kestrel-air's
    // with its tag, else stock's.
    static std::vector<uint8_t> header(bool ka, uint16_t pic, uint8_t feat = 0) {
        std::vector<uint8_t> p(4 + 42, 0);
        p[3] = 1;
        uint8_t* h = p.data() + 4;
        h[0] = 0x80; h[9] = 60; h[12] = (uint8_t)pic; h[13] = (uint8_t)(pic >> 8);
        h[14] = 0x80; h[15] = 0x07; h[16] = 0x38; h[17] = 0x04;
        const uint32_t cap = 16667u * pic;
        for (int i = 0; i < 4; i++) h[18 + i] = (uint8_t)(cap >> (8 * i));
        if (ka) { h[10] = 1; h[11] = feat; h[33] = 0x4B; }
        for (int i = 2; i < 42; i++) h[1] = (uint8_t)(h[1] + h[i]);
        return p;
    }
    // The link goes to another unit while a kestrel-air's last words - its version,
    // its flight controller's, its acks, its pictures' tags - are still queued for
    // the goggles.
    static constexpr uint8_t kFcWords[] = {0x4F, 0x4C, 0x44, 0x46, 0x43};
    void last_words_then(bool ka, const uint8_t (&who)[4], int live_ms = 0) {
        held = true;
        kestrel = true;
        for (int i = 0; i < 40; i++) {
            to_goggles(2, version());
            to_goggles(2, sky::Proto().build(0x02, kFcWords, sizeof kFcWords));
            to_goggles(2, ack(sky::CMD_SET_SAT, (uint8_t)(0x10 + i)));
            to_goggles(3, header(true, (uint16_t)(100 + i)));
        }
        link(0);
        kestrel = ka;
        { std::lock_guard<std::mutex> g(m); memcpy(peer, who, 4); }
        link(2);
        if (live_ms) live_until = ms() + (uint64_t)live_ms;
        held = false;
    }
    int asked(uint32_t code, int first, uint64_t since = 0) {
        std::lock_guard<std::mutex> g(m);
        int n = 0;
        for (const auto& r : requests) n += r.code == code && r.ms >= since && (first < 0 || r.first == first);
        return n;
    }
    std::vector<Command> sent(int cmd, uint64_t since = 0) {
        std::lock_guard<std::mutex> g(m);
        std::vector<Command> v;
        for (const auto& c : commands) if ((cmd < 0 || c.cmd == cmd) && c.ms >= since) v.push_back(c);
        return v;
    }

    int request(uint32_t code, const void* in, void* out, uint32_t cap, uint32_t* got) {
        const uint8_t first = in ? *(const uint8_t*)in : 0;
        {
            std::lock_guard<std::mutex> g(m);
            requests.push_back({ms(), code, first, state.load()});
        }
        if (got) *got = 0;
        if (code == (uint32_t)BB_SET_EVENT_SUBSCRIBE && in) {
            bb_set_event_callback_t e;
            memcpy(&e, in, sizeof e);
            std::lock_guard<std::mutex> g(m);
            events[e.event] = {e.callback, e.user};
            return 0;
        }
        if (code == (uint32_t)BB_SET_AP_MAC && in) {
            std::lock_guard<std::mutex> g(m);
            ap.assign((const uint8_t*)in, (const uint8_t*)in + 4);
            return 0;
        }
        if (code == (uint32_t)BB_SET_CANDIDATES && in) {
            const bb_conf_candidates_t* c = (const bb_conf_candidates_t*)in;
            std::lock_guard<std::mutex> g(m);
            candidates.assign(&c->mac_tab[0].addr[0], &c->mac_tab[0].addr[0] + 4 * c->mac_num);
            return 0;
        }
        if (code == (uint32_t)BB_GET_PAIR_RESULT && out && found) {
            bb_get_pair_out_t* r = (bb_get_pair_out_t*)out;
            r->slot_bmp = 1;
            memcpy(r->peer_mac[0].addr, bindable, 4);
            return 0;
        }
        if (code == (uint32_t)BB_GET_STATUS && out) {
            if (on_status) on_status();
            if (no_status > 0) {
                std::lock_guard<std::mutex> g(m);
                if (!told_now || *told_now == std::this_thread::get_id()) { no_status--; return -1; }
            }
            bb_get_status_out_t s;
            memset(&s, 0, sizeof s);
            s.role = BB_ROLE_DEV;
            {
                std::lock_guard<std::mutex> g(m);
                const bool late = told_now && *told_now != std::this_thread::get_id();
                const int is = late ? was_state : state.load();
                s.link_status[0].state = (decltype(s.link_status[0].state))is;
                if (is == 2) memcpy(s.link_status[0].peer_mac.addr, late ? was : peer, 4);
            }
            const uint32_t n = cap && cap < sizeof s ? cap : (uint32_t)sizeof s;
            memcpy(out, &s, n);
            if (got) *got = n;
            return 0;
        }
        if (code == (uint32_t)BB_REQUEST(BB_REQ_SET, 16)) {
            if (frame_rc) return frame_rc;
            if (frame_moves && state == 2) frame = first;
            return 0;
        }
        if (code == 0x0c5a0035 && out && cap >= offsetof(FrameStampInfo, retries)) {   // Open8030's frame info
            FrameStampInfo i;
            memset(&i, 0, sizeof i);
            i.version = 1;
            i.frame_ticks = frame == 2 ? 7267 : 8803;   // 4650.88 and 5633.92 us: 20 MHz
            i.frame_mode = (uint32_t)frame.load();
            const uint32_t n = offsetof(FrameStampInfo, retries);
            memcpy(out, &i, n);
            if (got) *got = n;
            return 0;
        }
        return code >> 24 == 0x0c ? -1 : 0;    // an Open8030 request it does not have
    }
    int write(int port, const uint8_t* b, uint32_t n) {
        if (port != 2) return (int)n;
        for (uint32_t i = 0; i + 12 <= n;) {
            const uint32_t len = (uint32_t)(b[i + 4] | b[i + 5] << 8) >> 4, whole = len + 11;
            if (b[i] != 0xFE || b[i + 1] != 0xA5 || i + whole > n) { i++; continue; }
            Command c{ms(), b[i + 6], b[i + 3], {b + i + 7, b + i + 6 + len}, state.load(), unit.load()};
            if (on_command) on_command(c);
            if (refuse_next.exchange(false)) return -1;
            c.state = state; c.unit = unit;
            { std::lock_guard<std::mutex> g(m); commands.push_back(c); }
            if (state == 2 && acks && c.cmd != no_ack) to_goggles(2, ack(c.cmd, c.seq));
            i += whole;
        }
        return (int)n;
    }
    static std::vector<uint8_t> ack(uint8_t cmd, uint8_t seq) {
        sky::Proto p;
        p.set_seq(seq);
        const uint8_t ok = 0;
        std::vector<uint8_t> f = p.build(cmd, &ok, 1);
        f[4] |= 8;                               // an answer
        f[2] = (uint8_t)(f[3] + f[4] + f[5]);
        const uint32_t c = sky::Proto::crc32c(f.data(), f.size() - 4);
        for (int i = 0; i < 4; i++) f[f.size() - 4 + (size_t)i] = (uint8_t)(c >> (8 * i));
        return f;
    }
    int read(int port, void* b, uint32_t n, int wait_ms) {
        std::unique_lock<std::mutex> g(m);
        auto& q = rx[port];
        if (held) { cv.wait_for(g, std::chrono::milliseconds(std::min(wait_ms, 5))); return -1; }
        if (port == 2 && state == 2 && says && ms() - said_ms >= 500) { said_ms = ms(); q.push_back(version()); }
        if (port == 2 && slow_ms) { g.unlock(); std::this_thread::sleep_for(std::chrono::milliseconds(slow_ms)); g.lock(); }
        if (port == 3 && big_left > 0) { const uint32_t k = std::min<uint32_t>(n, (uint32_t)big_left.load()); big_left -= (int)k; memset(b, 0x55, k); return (int)k; }
        if (port == 3 && ms() < live_until) {
            g.unlock(); std::this_thread::sleep_for(std::chrono::milliseconds(1)); g.lock();
            if (q.empty()) q.push_back(std::vector<uint8_t>(1400, 0x55));
        }
        cv.wait_for(g, std::chrono::milliseconds(wait_ms), [&] { return !q.empty(); });
        if (q.empty()) return -1;
        if (port == 3 && on_video) { g.unlock(); on_video(); g.lock(); }
        std::vector<uint8_t> f = std::move(q.front());
        q.pop_front();
        const uint32_t k = std::min<uint32_t>(n, (uint32_t)f.size());
        memcpy(b, f.data(), k);
        if (k < f.size()) q.emplace_front(f.begin() + k, f.end());
        return (int)k;
    }
};
inline FakeBb fake_bb;

extern "C" {
inline constexpr int kFakeSocket = 1000;   // + the port
const char* arlink_version(void) { return "a stand-in (tools/test/fake_bb.hpp)"; }
uint64_t arlink_socket_rx_ns(int) { return 0; }
int arlink_socket_poll_fd(int) { return -1; }
int arlink_socket_read_now(int s, void* b, uint32_t n) { return fake_bb.read(s - kFakeSocket, b, n, 0); }
int arlink_request(uint32_t code, const void* in, uint32_t, void* out, uint32_t cap, uint32_t* got, int) {
    return fake_bb.request(code, in, out, cap, got);
}
int bb_host_connect(bb_host_t** h, const char*, int) { fake_bb.opens++; *h = (bb_host_t*)&fake_bb; return 0; }
int bb_host_disconnect(bb_host_t*) { return 0; }
int bb_dev_getlist(bb_host_t*, bb_dev_list_t** l) { static bb_dev_t* one[2] = {(bb_dev_t*)&fake_bb, nullptr}; *l = (bb_dev_list_t*)one; return 1; }
int bb_dev_freelist(bb_dev_list_t*) { return 0; }
bb_dev_handle_t* bb_dev_open(bb_dev_t*) { return (bb_dev_handle_t*)&fake_bb; }
int bb_dev_close(bb_dev_handle_t*) { return 0; }
int bb_ioctl_ex(bb_dev_handle_t*, uint32_t code, const void* in, void* out, int) { return fake_bb.request(code, in, out, 0, nullptr); }
int bb_ioctl(bb_dev_handle_t*, uint32_t code, const void* in, void* out) { return fake_bb.request(code, in, out, 0, nullptr); }
int bb_socket_open(bb_dev_handle_t*, bb_slot_e, uint32_t port, uint32_t, bb_sock_opt_t*) { return kFakeSocket + (int)port; }
int bb_socket_close(int) { return 0; }
int bb_socket_read(int s, void* b, uint32_t n, int t) { return fake_bb.read(s - kFakeSocket, b, n, t); }
int bb_socket_write(int s, const void* b, uint32_t n, int) { return fake_bb.write(s - kFakeSocket, (const uint8_t*)b, n); }
}
