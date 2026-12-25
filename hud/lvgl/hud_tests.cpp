#include "controller.hpp"
#include "hud_source.hpp"
#include "hud_buffer.hpp"
#include <csignal>
#include <cstring>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <cstdio>
#include <sys/socket.h>
#include <unistd.h>

namespace {
void check(bool value, const char* text) { if (!value) throw std::runtime_error(text); }
template<class F> void rejects(F f, const char* text) {
    bool caught = false; try { f(); } catch (const std::exception&) { caught = true; } check(caught, text);
}
// The canopy, each thing it draws from changed alone: the picture changes, and is
// what one drawn with nothing kept from before is. A thing left out of what a
// region is known by (HudView::signature) keeps the old picture; one left out of
// what is drawn (HudView::drawn) changes none.
void every_reading(const char* assets) {
    using namespace kestrel_ui;
    HudData data; data.show_status = true; data.status = "NO RF LINK";
    for (auto& p : data.panels) {
        p.visible = p.fresh = true; p.shade = p.rule = p.block = .8f; p.dim = p.rail_dim = .9f; p.state_opacity = .7f;
        p.upper_level = .5f; p.lower_level = .5f;
        p.primary = "11.8"; p.primary_unit = "V"; p.secondary = "2.1"; p.secondary_unit = "A"; p.state = "ACRO";
        p.upper_label = "CELL"; p.lower_label = "SAG"; p.detail1 = "VRX 11.5V"; p.detail2 = "MCS 8";
        p.detail1_tail = " 58C"; p.detail2_tail = " 40"; 
    }
    data.panels[0].recording = "REC 0:12";
    InlineHud kept(1920, 1080, assets);
    kept.update(data, 0);
    auto drawn_as_new = [&](const std::string& what, bool shown = true) {
        kept.update(data, 0);
        if (shown != (kept.changed_regions() != 0)) throw std::runtime_error(what + (shown ? ": changed, and the picture did not" : ": is not drawn, and the picture changed"));
        InlineHud cold(1920, 1080, assets);
        cold.update(data, 0);
        for (size_t i = 0; i < kept.layout().regions.size(); ++i)
            if (std::memcmp(kept.image(i)->data, cold.image(i)->data, cold.image(i)->data_size))
                throw std::runtime_error(what + ": the picture is not a fresh one's");
    };
    for (int side = 0; side < 2; ++side) {
        auto& p = data.panels[side];
        const std::string at = side ? "right " : "left ";
        struct F { const char* name; float HudPanelData::*v; };
        for (F f : {F{"shade", &HudPanelData::shade}, F{"rule", &HudPanelData::rule}, F{"block", &HudPanelData::block}, F{"dim", &HudPanelData::dim},
                    F{"rail_dim", &HudPanelData::rail_dim}, F{"upper_level", &HudPanelData::upper_level}, F{"lower_level", &HudPanelData::lower_level},
                    F{"state_opacity", &HudPanelData::state_opacity}}) { p.*f.v -= .3f; drawn_as_new(at + f.name); }
        struct S { const char* name; std::string HudPanelData::*v; };
        for (S s : {S{"primary", &HudPanelData::primary}, S{"primary_unit", &HudPanelData::primary_unit}, S{"secondary", &HudPanelData::secondary},
                    S{"secondary_unit", &HudPanelData::secondary_unit}, S{"state", &HudPanelData::state}, S{"upper_label", &HudPanelData::upper_label},
                    S{"lower_label", &HudPanelData::lower_label}, S{"detail1", &HudPanelData::detail1}, S{"detail1_tail", &HudPanelData::detail1_tail},
                    S{"detail2", &HudPanelData::detail2}, S{"detail2_tail", &HudPanelData::detail2_tail}}) { p.*s.v += "1"; drawn_as_new(at + s.name); }
        p.recording = "REC 0:13"; drawn_as_new(at + "recording", side == 0);
        struct I { const char* name; int HudPanelData::*v; };
        for (I a : {I{"detail1_alert", &HudPanelData::detail1_alert}, I{"detail2_alert", &HudPanelData::detail2_alert},
                    I{"lower_alert", &HudPanelData::lower_alert}, I{"supply_alert", &HudPanelData::supply_alert}})
            for (int level : {1, 2}) { p.*a.v = level; drawn_as_new(at + a.name); }
        struct B { const char* name; bool HudPanelData::*v; bool right; };
        for (B b : {B{"fresh", &HudPanelData::fresh, false}, B{"armed", &HudPanelData::armed, true}, B{"picked", &HudPanelData::picked, true},
                    B{"detail1_quiet", &HudPanelData::detail1_quiet, true}, B{"visible", &HudPanelData::visible, true}}) {
            p.*b.v = !(p.*b.v); drawn_as_new(at + b.name, side == 0 || b.right);
        }
        p.visible = true; drawn_as_new(at + "visible again");
    }
    data.status = "SEARCHING"; drawn_as_new("status");
    data.show_status = false; drawn_as_new("show_status");
    data.details = false; drawn_as_new("details");
    data.text_scale += 2; drawn_as_new("text_scale");
    data.theme = 1; drawn_as_new("theme");
    data.simulated = true; drawn_as_new("simulated", false);
    data.enabled = false; drawn_as_new("enabled");
}
}
int main(int argc, char** argv) {
    using namespace kestrel_ui;
    using namespace kestrel_ui::hud_ipc;
    try {
        if (argc != 3 && argc != 4) throw std::runtime_error("Usage: hud-tests ASSETS HUD_EXECUTABLE [vector]");
        const bool vector = argc == 4 && std::string(argv[3]) == "vector";
        HudData data; data.status = "NO RF LINK"; data.panels[1].upper_label = "RC RSSI"; data.panels[1].upper_level = 0.45f;
        data.panels[0].recording = "REC 2:03";
        data.panels[1].detail1_tail = " • 88C"; data.panels[1].detail1_alert = 2;
        data.panels[1].lower_alert = 1;
        const auto wire = encode(data);
        check(encode(decode_data(wire)) == wire, "HUD schema round trip");
        auto bad_alert = wire; bad_alert.back() = 3;
        rejects([&] { decode_data(bad_alert); }, "Unknown alert rejected");
        auto short_wire = wire; short_wire.pop_back(); rejects([&] { decode_data(short_wire); }, "Truncated fields rejected");
        auto extra_wire = wire; extra_wire.push_back(0); rejects([&] { decode_data(extra_wire); }, "Trailing fields rejected");
        auto bad_flag = wire; bad_flag[0] = 2; rejects([&] { decode_data(bad_flag); }, "Non-boolean flags rejected");
        data.panels[0].primary.assign(129, 'x'); rejects([&] { encode(data); }, "Long strings rejected");
        data.panels[0].primary = "--"; data.panels[0].dim = std::numeric_limits<float>::quiet_NaN();
        rejects([&] { encode(data); }, "NaN presentation values rejected");
        HudData metrics;
        metrics.metrics.push_back({HudMetricId::Rc, true, true, .45f, "RC RSSI", "45", "%", {"0", "25", "50", "75", "100"}});
        check(encode(decode_data(encode(metrics))) == encode(metrics), "Display-ready metric round trip");
        metrics.metrics.push_back(metrics.metrics.front());
        rejects([&] { encode(metrics); }, "Duplicate metric IDs rejected");
        {
            // Damage: the bounds of the pixels that changed, nothing when none did.
            std::vector<uint8_t> x(40 * 30 * 4, 0), y = x;
            check(changed_area(x.data(), y.data(), 40, 30).empty(), "No change, no damage");
            y[(5 * 40 + 7) * 4 + 3] = 255; y[(12 * 40 + 30) * 4] = 1;
            check(changed_area(x.data(), y.data(), 40, 30) == Rect{7, 5, 24, 8}, "Damage bounds every changed pixel");
            check(unite(Rect{7, 5, 24, 8}, Rect{0, 0, 2, 2}) == Rect{0, 0, 31, 13} && unite(Rect{}, Rect{1, 1, 1, 1}) == Rect{1, 1, 1, 1},
                  "Damage unites");
            Frame f; f.slot = 1; f.changed_regions = 1; f.damage[0] = {7, 5, 24, 8};
            check(decode_frame(encode(f)).damage[0] == f.damage[0], "Damage round trip");
        }
        Layout layout{1920, 1080, {{0, 720, 960, 360, Role::LeftWing}}};
        check(decode_layout(encode(layout)) == layout, "Surface layout round trip");
        auto bad_layout = layout; bad_layout.regions[0].width = 2000;
        rejects([&] { bad_layout.validate(); }, "Out-of-viewport regions rejected");
        bad_layout = layout; bad_layout.regions.assign(9, layout.regions[0]);
        rejects([&] { bad_layout.validate(); }, "Excessive region counts rejected");
        int sockets[2]; check(!socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, sockets), "Socket pair");
        {
            HudBuffer buffer(layout);
            check(send(sockets[0], Type::Setup, 0, encode(layout), buffer.fd()), "Descriptor transfer");
            Packet packet; check(receive(sockets[1], packet) && packet.type == Type::Setup && packet.fd >= 0, "Setup received");
            check(fcntl(packet.fd, F_GETFD) & FD_CLOEXEC, "Received descriptor is close-on-exec");
            const int fd = packet.fd; packet.fd = -1;
            HudBuffer peer(decode_layout(packet.payload), fd);
            buffer.region(1, 0)[17] = 123;
            check(peer.region(1, 0)[17] == 123, "Shared pixels are shared, not socket-copied");
            rejects([&] { peer.region(2, 0); }, "Invalid buffer slot rejected");
        }
        const uint8_t bad_header[16]{};
        check(::send(sockets[0], bad_header, sizeof(bad_header), 0) == sizeof(bad_header), "Malformed test packet sent");
        rejects([&] { Packet packet; receive(sockets[1], packet); }, "Unknown protocol header rejected");
        close(sockets[0]); close(sockets[1]);

        lv_init();
        {
            auto* display = lv_display_create(1920, 1080); lv_display_set_color_format(display, LV_COLOR_FORMAT_ARGB8888);
            {
                Model model; Controller controller(model);
                uint64_t now = monotonic_us();
                model.backend.vrx.stamp_us = now; model.backend.vrx.connected = true; model.backend.vrx.mcs = 10;
                model.backend.vrx.voltage_mv = 11512; model.backend.vrx.cpu_temperature_x100 = 5800;
                auto& f = model.backend.flight; f.stamp_us = now; f.have_pack_v = true; f.pack_v = 11.8f;
                f.have_amps = true; f.amps = 0.1f; f.have_rssi = true; f.rssi_pct = 45; f.arm = 0;
                model.visual.visible = true; model.visual.rule = model.visual.shade = model.visual.block = 1;
                const HudStyle style = vector ? HudStyle::Vector : HudStyle::Canopy;
                InlineHud reference(1920, 1080, argv[1], style);
                // The worker by another name: which HUD it is, is said, not read off it.
                char dir[] = "/tmp/hud-test-XXXXXX"; check(mkdtemp(dir), "A directory");
                const std::string renamed = std::string(dir) + "/hud";
                check(!symlink(std::filesystem::absolute(argv[2]).c_str(), renamed.c_str()), "The worker renamed");
                {
                    // Asked to be the other one, it ends: no empty gauges.
                    HudClient wrong(1920, 1080, argv[1], renamed, vector ? HudStyle::Canopy : HudStyle::Vector);
                    const uint64_t give_up = monotonic_us() + 4000000;
                    while (!wrong.restarts() && monotonic_us() < give_up) { wrong.update(controller.hud_data(now), monotonic_us()); usleep(2000); }
                    check(wrong.restarts() && !wrong.frames(), "A worker of the other style draws nothing");
                }
                HudClient worker(1920, 1080, argv[1], renamed, style);
                auto compare = [&](const HudData& given) {
                    reference.update(given, monotonic_us());
                    // Drawn with nothing kept from before: what the reference
                    // and the worker both leave out would not show between them.
                    InlineHud cold(1920, 1080, argv[1], style);
                    cold.update(given, monotonic_us());
                    const auto before = worker.frames(); const uint64_t deadline = monotonic_us() + 4000000;
                    do {
                        worker.update(given, monotonic_us());
                        if (worker.frames() > before) break;
                        usleep(2000);
                    } while (monotonic_us() < deadline);
                    check(worker.frames() > before, "Worker returned a frame");
                    check(worker.layout() == reference.layout(), "Worker surface bounds match reference");
                    for (size_t i = 0; i < reference.layout().regions.size(); ++i) {
                        const auto* a = reference.image(i); const auto* b = worker.image(i);
                        check(a && b && a->data_size == b->data_size && !std::memcmp(a->data, b->data, a->data_size),
                              "Shared worker frame differs from synchronous renderer");
                        check(!std::memcmp(a->data, cold.image(i)->data, a->data_size), "Kept regions differ from a fresh render");
                    }
                    check(worker.restarts() == 0, "Normal frames require no renderer restart");
                };
                compare(controller.hud_data(now));
                if (!vector) every_reading(argv[1]);
                f.rssi_pct = 0; compare(controller.hud_data(now));
                const uint32_t rc_damage = vector ? (1u << 2) | (1u << 4) : 1u << 1;
                check(worker.changed_regions() == rc_damage && reference.changed_regions() == rc_damage,
                      "RSSI updates damage only RC instrument regions");
                {
                    const auto d = worker.damage(vector ? 2 : 1);
                    check(!d.empty() && d == reference.damage(vector ? 2 : 1), "Worker damage matches the pixels");
                }
                if (!vector) {
                    // A voltage: its digits on the left blade, nothing else.
                    f.pack_v = 11.76f; compare(controller.hud_data(now));
                    const auto& left = worker.layout().regions[0]; const auto d = worker.damage(0);
                    check(worker.changed_regions() == 1u << 0 && uint64_t(d.width) * d.height < uint64_t(left.width) * left.height / 8,
                          "A voltage draws its digits again, not the blade");
                    // Readings the canopy does not show are no new frame: the
                    // altitude, and a cell voltage that lights the same blocks.
                    model.per_cell = false; f.have_cell_v = true; f.cell_v = 3.92f; controller.tick(now); compare(controller.hud_data(now));
                    const auto seen = worker.frames();
                    f.have_alt = true;
                    for (int i = 0; i < 20; ++i) {
                        f.alt_m = float(i); f.cell_v = 3.92f + .0002f * float(i % 5);
                        worker.update(controller.hud_data(now), monotonic_us()); usleep(2000);
                    }
                    check(worker.frames() == seen, "Readings the canopy does not show draw nothing");
                    f.have_cell_v = f.have_alt = false; compare(controller.hud_data(now));
                }
                controller.set_scene(SceneMode::GalleryBrowse); compare(controller.hud_data(now));
                for (size_t i = 0; i < worker.layout().regions.size(); ++i) {
                    const auto* image = worker.image(i);
                    for (size_t j = 0; j < image->data_size; ++j) check(image->data[j] == 0, "Gallery HUD surfaces are transparent");
                }
                const auto hidden_frames = worker.frames();
                controller.set_scene(SceneMode::GalleryPlayback); f.pack_v = 11.5f;
                for (int i = 0; i < 8; ++i) { worker.update(controller.hud_data(now), monotonic_us()); usleep(2000); }
                check(worker.frames() == hidden_frames, "Hidden telemetry changes do not trigger HUD drawing");
                controller.set_scene(SceneMode::Live); f.rssi_pct = 80; compare(controller.hud_data(now));
                // Kill only the passive renderer. State and graphics host survive.
                const int old_pid = worker.pid(); kill(old_pid, SIGKILL);
                const uint64_t deadline = monotonic_us() + 5000000;
                const auto before = worker.frames();
                do { worker.update(controller.hud_data(now), monotonic_us()); usleep(2000); }
                while ((worker.pid() == old_pid || worker.frames() == before) && monotonic_us() < deadline);
                check(worker.pid() > 0 && worker.pid() != old_pid && worker.frames() > before && worker.restarts() == 1,
                      "Killed HUD restarts and receives current data");
                check(!model.menu_open && f.rssi_pct == 80, "Renderer restart cannot change UI/telemetry state");
            }
            lv_display_delete(display);
        }
        lv_deinit();
        std::puts("PASS: strict schema, fd/shared buffers, exact worker pixels, gallery pause and crash/resync");
        return 0;
    } catch (const std::exception& e) { std::fprintf(stderr, "FAIL: %s\n", e.what()); return 1; }
}
