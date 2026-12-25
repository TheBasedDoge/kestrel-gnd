#include "hud_source.hpp"
#include "hud_view.hpp"
#include "clock.hpp"
#include <array>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

namespace kestrel_ui {
namespace {
void drop_images(std::vector<lv_image_dsc_t>& images) {
    for (auto& image : images) { lv_image_cache_drop(&image); lv_image_header_cache_drop(&image); }
}
void images_for(std::vector<lv_image_dsc_t>& images, const HudBuffer& buffer, uint32_t slot) {
    const auto& layout = buffer.layout(); images.resize(layout.regions.size());
    for (size_t i = 0; i < images.size(); ++i) {
        const auto& r = layout.regions[i]; auto& image = images[i]; image = {};
        image.header.magic = LV_IMAGE_HEADER_MAGIC; image.header.cf = LV_COLOR_FORMAT_ARGB8888;
        image.header.w = r.width; image.header.h = r.height; image.header.stride = r.width * 4;
        image.data_size = r.bytes(); image.data = buffer.region(slot, i);
    }
}
}
struct InlineHud::Impl {
    std::unique_ptr<HudRenderer> view;
    HudBuffer buffer;
    std::vector<lv_image_dsc_t> images;
    std::vector<uint8_t> previous;
    uint64_t revision = 0;
    uint32_t slot = 0;
    uint32_t changed = 0;
    std::array<hud_ipc::Rect, hud_ipc::max_regions> damage{};
    Impl(int w, int h, const std::string& assets, HudStyle style) : view(make_hud_renderer(style, w, h, assets)), buffer(view->layout()) {}
    ~Impl() { drop_images(images); }
};
InlineHud::InlineHud(int w, int h, const std::string& assets, HudStyle style) : impl_(std::make_unique<Impl>(w, h, assets, style)) {}
InlineHud::~InlineHud() = default;
void InlineHud::update(const HudData& data, uint64_t) {
    impl_->changed = 0; impl_->damage = {};
    auto wire = hud_ipc::encode(data); if (wire == impl_->previous) return;
    const uint32_t old_slot = impl_->slot;
    drop_images(impl_->images); impl_->slot = 1 - impl_->slot;
    impl_->view->render(data, impl_->buffer, impl_->slot); images_for(impl_->images, impl_->buffer, impl_->slot);
    for (size_t i = 0; i < impl_->view->layout().regions.size(); ++i) {
        const auto& r = impl_->view->layout().regions[i];
        auto& d = impl_->damage[i];
        d = impl_->previous.empty() ? hud_ipc::Rect{0, 0, r.width, r.height}
            : hud_ipc::changed_area(impl_->buffer.region(old_slot, i), impl_->buffer.region(impl_->slot, i), r.width, r.height);
        if (!d.empty()) impl_->changed |= 1u << i;
    }
    impl_->previous = std::move(wire); ++impl_->revision;
}
const hud_ipc::Layout& InlineHud::layout() const { return impl_->view->layout(); }
const lv_image_dsc_t* InlineHud::image(size_t i) const { return i < impl_->images.size() ? &impl_->images[i] : nullptr; }
uint64_t InlineHud::revision() const { return impl_->revision; }
uint32_t InlineHud::changed_regions() const { return impl_->changed; }
hud_ipc::Rect InlineHud::damage(size_t i) const { return i < impl_->damage.size() ? impl_->damage[i] : hud_ipc::Rect{}; }
size_t InlineHud::cache_bytes() const { return impl_->view->cache_bytes(); }
uint64_t InlineHud::rasters() const { return impl_->view->rasters(); }

struct HudClient::Impl {
    int width, height, socket = -1;
    const HudStyle style;                    // what it draws from (update())
    pid_t child = -1;
    std::string assets, executable;
    hud_ipc::Layout layout;
    std::unique_ptr<HudBuffer> buffer;
    std::vector<lv_image_dsc_t> images;
    std::vector<uint8_t> last_sent;
    std::vector<std::pair<uint32_t, uint64_t>> releases;
    uint64_t revision = 0, sequence = 0, sent = 0, accepted = 0, progress_at = 0, retry_at = 0;
    uint64_t restarts = 0, frames = 0;
    // Renderers in a row that ended without one picture. A renderer that is not
    // the one this was built with (its style, its protocol) never gives any, and
    // was started again every half second for ever: after kTries it is said once,
    // loudly, and tried only every 30 s, in silence - for what may pass (memory
    // short at a start) or a file put right. One that did draw and then failed is
    // started again after half a second, as ever: in flight that is the least gap.
    static constexpr int kTries = 5;
    int without_picture = 0;
    bool dark() const { return without_picture >= kTries; }
    void ended(const char* why, uint64_t now) {
        const bool was = dark();
        ++without_picture;                   // (0 again at a picture: packet())
        const uint64_t wait = without_picture < 2 ? 500000 : dark() ? 30000000 : 500000ull << (without_picture - 1);
        retry_at = now + wait;
        if (was && dark()) return;
        if (dark()) std::fprintf(stderr, "NO HUD: %s ENDED %d TIMES WITHOUT ONE PICTURE (the last: %s; asked for the %s HUD, protocol %u) - "
                                 "is it from another build? Tried again every 30 s, not logged\n",
                                 executable.c_str(), without_picture, why, hud_style_name(style), unsigned(hud_ipc::version));
        else std::fprintf(stderr, "HUD disconnected: %s; renderer will restart in %llu ms\n", why, (unsigned long long)(wait / 1000));
    }
    int front = -1;
    bool setup = false;
    uint32_t changed = 0;
    std::array<hud_ipc::Rect, hud_ipc::max_regions> damage{};
    hud_ipc::Frame stats;
    // Renderers asked to end and not yet reaped. stop() never waits for one:
    // a renderer stuck in the kernel (D state, under memory pressure) cannot
    // exit until it leaves it, and a wait here would hold the UI as long.
    struct Dying { pid_t pid; uint64_t since; bool killed; };
    std::vector<Dying> dying;
    Impl(int w, int h, std::string a, std::string e, HudStyle s) : width(w), height(h), style(s), assets(std::move(a)), executable(std::move(e)) {
        // The first one too: one that cannot be started is tried again, and said,
        // as one that ends (ended()) - without a HUD the goggles are still a picture.
        const uint64_t now = monotonic_us();
        try { start(now); } catch (const std::exception& x) { ended(x.what(), now); }
    }
    ~Impl() {
        stop();
        // At exit, a short wait; whatever is left is init's to reap.
        for (int i = 0; i < 50 && !dying.empty(); ++i) { reap(monotonic_us()); if (!dying.empty()) usleep(10000); }
    }
    // SIGTERM first; SIGKILL 200 ms later; reaped whenever it has gone.
    void reap(uint64_t now) {
        for (auto it = dying.begin(); it != dying.end();) {
            const pid_t r = waitpid(it->pid, nullptr, WNOHANG);
            if (r == it->pid || (r < 0 && errno == ECHILD)) { it = dying.erase(it); continue; }
            if (!it->killed && now - it->since > 200000) { kill(it->pid, SIGKILL); it->killed = true; }
            ++it;
        }
    }
    void stop() {
        drop_images(images); images.clear(); buffer.reset(); layout = {}; releases.clear();
        front = -1; setup = false; last_sent.clear(); sent = accepted = 0;
        if (socket >= 0) { close(socket); socket = -1; }
        if (child > 0) {
            kill(child, SIGTERM);
            dying.push_back({child, monotonic_us(), false});
            reap(monotonic_us());
            child = -1;
        }
        ++revision;
    }
    // Spawned, not forked: fork() copies this whole process's memory map, which
    // holds the radio's real-time threads up while it is made (base/shell.cpp)
    // - and the renderer is restarted at run time, in flight, when it stalls.
    // The renderer needs no parent-death signal: it ends at the IPC socket's
    // EOF, which the kernel delivers however this process goes.
    void start(uint64_t now) {
        int pair[2];
        if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, pair)) throw std::runtime_error("Cannot create HUD IPC pair");
        // The child's end becomes its fd 3. A dup2 onto the same number would
        // keep its close-on-exec flag, so it is moved off 3 first.
        if (pair[1] == 3) {
            const int moved = fcntl(pair[1], F_DUPFD_CLOEXEC, 4);
            close(pair[1]);
            if (moved < 0) { close(pair[0]); throw std::runtime_error("Cannot prepare HUD IPC"); }
            pair[1] = moved;
        }
        const std::string w = std::to_string(width), h = std::to_string(height);
        const char* argv[] = {executable.c_str(), "--ipc-fd", "3", "--width", w.c_str(), "--height", h.c_str(),
                              "--assets", assets.c_str(), "--style", hud_style_name(style), nullptr};
        posix_spawn_file_actions_t fa;
        posix_spawnattr_t at;
        posix_spawn_file_actions_init(&fa);
        posix_spawnattr_init(&at);
        sigset_t none, defaults;
        sigemptyset(&none);
        sigemptyset(&defaults);
        for (int s : {SIGPIPE, SIGTERM, SIGINT, SIGUSR1}) sigaddset(&defaults, s);
        int rc = posix_spawn_file_actions_adddup2(&fa, pair[1], 3);
        if (!rc) rc = posix_spawn_file_actions_addopen(&fa, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
        if (!rc) rc = posix_spawnattr_setsigmask(&at, &none);
        if (!rc) rc = posix_spawnattr_setsigdefault(&at, &defaults);
        if (!rc) rc = posix_spawnattr_setflags(&at, POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF);
        pid_t pid = -1;
        if (!rc) rc = posix_spawn(&pid, executable.c_str(), &fa, &at, const_cast<char* const*>(argv), ::environ);
        posix_spawn_file_actions_destroy(&fa);
        posix_spawnattr_destroy(&at);
        close(pair[1]);
        if (rc) { close(pair[0]); throw std::runtime_error(std::string("Cannot start kestrel-hud: ") + std::strerror(rc)); }
        child = pid; socket = pair[0]; progress_at = now;
        if (!dark()) std::printf("HUD_PROCESS pid=%d executable=%s restarts=%llu\n", int(child), executable.c_str(), (unsigned long long)restarts);
    }
    void packet(hud_ipc::Packet& p, uint64_t now) {
        using namespace hud_ipc;
        if (p.fd >= 0) throw std::runtime_error("Unexpected fd from HUD renderer");
        if (p.type == Type::Hello) {
            if (buffer || p.sequence != 0) throw std::runtime_error("Duplicate HUD setup");
            auto next = decode_layout(p.payload);
            if (next.width != uint32_t(width) || next.height != uint32_t(height)) throw std::runtime_error("HUD viewport mismatch");
            buffer = std::make_unique<HudBuffer>(next); layout = next; ++revision;
        } else if (p.type == Type::Frame && setup) {
            const auto f = decode_frame(p.payload);
            if (!p.sequence || p.sequence > sent || p.sequence <= accepted || int(f.slot) == front)
                throw std::runtime_error("Invalid HUD frame sequence/lease");
            if (f.changed_regions >> layout.regions.size()) throw std::runtime_error("Invalid HUD damage mask");
            for (size_t i = 0; i < f.damage.size(); ++i) {
                const auto& d = f.damage[i];
                const bool changed_here = f.changed_regions >> i & 1u;
                if (d.empty() == changed_here || (changed_here && (uint64_t(d.x) + d.width > layout.regions[i].width ||
                                                                   uint64_t(d.y) + d.height > layout.regions[i].height)))
                    throw std::runtime_error("Invalid HUD damage");
            }
            // update() runs only between completed synchronous UI refreshes.
            // The old front buffer cannot be released while draw tasks use it.
            drop_images(images);
            if (front >= 0) releases.emplace_back(uint32_t(front), accepted);
            front = int(f.slot); accepted = p.sequence; stats = f;
            images_for(images, *buffer, f.slot); ++revision; ++frames;
            if (dark()) std::printf("HUD_PROCESS pid=%d: the HUD is there after all\n", int(child));
            without_picture = 0;
            changed |= f.changed_regions;
            for (size_t i = 0; i < damage.size(); ++i) damage[i] = hud_ipc::unite(damage[i], f.damage[i]);
        } else throw std::runtime_error("Unexpected HUD renderer message");
        progress_at = now;
    }
};
HudClient::HudClient(int w, int h, const std::string& assets, const std::string& executable, HudStyle style)
    : impl_(std::make_unique<Impl>(w, h, assets, executable, style)) {}
HudClient::~HudClient() = default;
void HudClient::update(const HudData& data, uint64_t now) {
    auto& s = *impl_;
    s.changed = 0; s.damage = {};
    s.reap(now);
    if (s.socket < 0) {
        if (now < s.retry_at) return;
        // One renderer at a time while memory is short: the next starts once
        // the last has gone, or after 3 s if it will not go.
        if (!s.dying.empty() && now - s.dying.front().since < 3000000) return;
        try { s.start(now); } catch (const std::exception& e) { s.ended(e.what(), now); return; }
    }
    try {
        for (int i = 0; i < 8; ++i) { hud_ipc::Packet p; if (!hud_ipc::receive(s.socket, p)) break; s.packet(p, now); }
        if (s.buffer && !s.setup) {
            if (!hud_ipc::send(s.socket, hud_ipc::Type::Setup, 0, hud_ipc::encode(s.layout), s.buffer->fd())) return;
            s.setup = true;
        }
        for (size_t i = 0; i < s.releases.size();) {
            const auto [slot, seq] = s.releases[i]; hud_ipc::Frame f; f.slot = slot;
            if (!hud_ipc::send(s.socket, hud_ipc::Type::Release, seq, hud_ipc::encode(f))) break;
            s.releases.erase(s.releases.begin() + i);
        }
        if (s.setup) {
            // The canopy is sent what it draws. All of the readings, it drew
            // the same picture again for each altitude, current and voltage
            // sample: ~15 a second in flight, at ~30 ms each on an AR9311
            // (gehee, 12-19).
            auto wire = hud_ipc::encode(s.style == HudStyle::Canopy ? HudView::drawn(data) : data);
            if (wire != s.last_sent) {
                const uint64_t seq = s.sequence + 1;
                if (hud_ipc::send(s.socket, hud_ipc::Type::Data, seq, wire)) {
                    if (s.sent == s.accepted) s.progress_at = now;
                    s.sequence = s.sent = seq; s.last_sent = std::move(wire);
                }
            }
        }
        if ((!s.setup || s.sent > s.accepted) && now >= s.progress_at && now - s.progress_at > 2000000)
            throw std::runtime_error("HUD renderer stalled");
    } catch (const std::exception& e) {
        s.stop(); ++s.restarts; s.ended(e.what(), now);
    }
}
const hud_ipc::Layout& HudClient::layout() const { return impl_->layout; }
const lv_image_dsc_t* HudClient::image(size_t i) const { return i < impl_->images.size() ? &impl_->images[i] : nullptr; }
uint64_t HudClient::revision() const { return impl_->revision; }
uint32_t HudClient::changed_regions() const { return impl_->changed; }
hud_ipc::Rect HudClient::damage(size_t i) const { return i < impl_->damage.size() ? impl_->damage[i] : hud_ipc::Rect{}; }
size_t HudClient::cache_bytes() const { return impl_->stats.cache_bytes; }
uint64_t HudClient::rasters() const { return impl_->stats.rasters; }
int HudClient::pid() const { return int(impl_->child); }
bool HudClient::dark() const { return impl_->dark(); }
uint64_t HudClient::restarts() const { return impl_->restarts; }
uint64_t HudClient::frames() const { return impl_->frames; }
uint64_t HudClient::render_us() const { return impl_->stats.render_us; }
} // namespace kestrel_ui
