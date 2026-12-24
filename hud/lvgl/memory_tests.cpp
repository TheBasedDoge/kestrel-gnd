// What the receiver keeps after UI Scaling has been moved through its range:
// the AR9311 receivers have little RAM, and anything a sweep leaves behind
// stays for the rest of the session (gehee/fpvOS#33).
#include "display.hpp"
#include "view.hpp"
#include "controller.hpp"
#include "hud_source.hpp"
#include "perspective_text.hpp"
#include <malloc.h>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

namespace {
// Heap in use: the arena's blocks and those glibc mapped on their own.
size_t heap_in_use() { const auto m = mallinfo2(); return m.uordblks + m.hblkhd; }
long rss_anon_kb() {
    std::ifstream status("/proc/self/status");
    for (std::string line; std::getline(status, line);)
        if (line.rfind("RssAnon:", 0) == 0) return std::stol(line.substr(8));
    return -1;
}
// kestrel-gnd draws the HUD in kestrel-hud (HudClient): its own View has no
// HUD text, as here.
class NoHud final : public kestrel_ui::HudSource {
public:
    void update(const kestrel_ui::HudData&, uint64_t) override {}
    const kestrel_ui::hud_ipc::Layout& layout() const override { return layout_; }
    const lv_image_dsc_t* image(size_t) const override { return nullptr; }
    uint64_t revision() const override { return 0; }
    uint32_t changed_regions() const override { return 0; }
    kestrel_ui::hud_ipc::Rect damage(size_t) const override { return {}; }
    size_t cache_bytes() const override { return 0; }
    uint64_t rasters() const override { return 0; }
private:
    kestrel_ui::hud_ipc::Layout layout_;
};
}

int main(int argc, char** argv) {
    try {
        if (argc != 2) throw std::runtime_error("Usage: lvgl_memory_test GENERATED_1080P_ASSETS");
        lv_init();
        kestrel_ui::Display display(1920, 1080, "");
        {
            // The receiver's menu, as kestrel-gnd draws it.
            NoHud hud;
            kestrel_ui::Model model;
            kestrel_ui::Controller controller(model);
            kestrel_ui::View view(controller, 1920, 1080, argv[1], &hud);
            uint64_t now = 1000000;
            auto frames = [&](int n) {
                for (int i = 0; i < n; ++i) {
                    now += 33000; model.backend.vrx.stamp_us = now; model.backend.vrx.connected = true;
                    controller.tick(now); view.update(now); lv_tick_inc(33); lv_refr_now(display.lv_display());
                }
            };
            // Every UI Scaling step on a few tabs, then 1.0 for a while: what a
            // pilot does looking for the size they like.
            auto sweep = [&] {
                model.menu_open = true; model.stage = kestrel_ui::MenuStage::Browse;
                for (int scale = 5; scale <= 20; ++scale) {
                    model.ui_scale = scale;
                    for (int tab = 0; tab < 4; ++tab) { model.side = tab % 2; model.tab = tab; model.selected = 0; frames(3); }
                }
                model.ui_scale = 10; model.tab = 0;
                frames(200);
                model.menu_open = false;
                frames(200);
            };
            frames(30);
            const size_t start_heap = heap_in_use(); const long start_rss = rss_anon_kb();
            sweep();
            const size_t one_heap = heap_in_use(); const long one_rss = rss_anon_kb();
            sweep(); sweep();
            const size_t three_heap = heap_in_use(); const long three_rss = rss_anon_kb();
            std::printf("menu: heap in use %zu -> %zu -> %zu KiB, RssAnon %ld -> %ld -> %ld KiB (start, one sweep, three), %zu atlases\n",
                        start_heap / 1024, one_heap / 1024, three_heap / 1024, start_rss, one_rss, three_rss,
                        kestrel_ui::PerspectiveText::loaded_fonts());
            // Back at one scale with the menu closed, only that scale's sizes
            // are still wanted. What a sweep may leave: the menu's and the
            // idle screen's text caches filled to their 1 MiB budgets, and
            // the atlases of the sizes still drawn (it was 8.5 MiB and 37
            // atlases when every size stayed loaded). More sweeps add nothing.
            if (one_heap > start_heap + 5 * 1024 * 1024)
                throw std::runtime_error("a UI Scaling sweep left more than 5 MiB of heap in use");
            if (three_heap > one_heap + 256 * 1024)
                throw std::runtime_error("each UI Scaling sweep leaves more heap in use");
            if (kestrel_ui::PerspectiveText::loaded_fonts() > 8)
                throw std::runtime_error("the menu still holds atlases of sizes it no longer draws");
        }
        {
            // kestrel-hud's HUD text, which follows UI Scaling too.
            kestrel_ui::InlineHud hud(1920, 1080, argv[1]);
            kestrel_ui::HudData data;
            uint64_t now = 1000000;
            auto frames = [&](int n) {
                for (int i = 0; i < n; ++i) {
                    now += 33000; data.status = "REC " + std::to_string(now / 33000);  // a HUD frame each time
                    hud.update(data, now);
                }
            };
            const size_t start_heap = heap_in_use();
            for (int scale = 5; scale <= 20; ++scale) { data.text_scale = scale; frames(10); }
            data.text_scale = 10; frames(400);
            const size_t end_heap = heap_in_use();
            std::printf("hud: heap in use %zu -> %zu KiB, %zu atlases\n", start_heap / 1024, end_heap / 1024,
                        kestrel_ui::PerspectiveText::loaded_fonts());
            if (kestrel_ui::PerspectiveText::loaded_fonts() > 4)
                throw std::runtime_error("the HUD still holds atlases of sizes it no longer draws");
        }
        {
            // A frame drawing more sizes than the cap (an edited row's value
            // shrunk to fit, the tricks screen) keeps them all for the frame:
            // none is read from the card again mid-draw. Later frames drawing
            // fewer let the rest go.
            kestrel_ui::PerspectiveText text(std::string(argv[1]) + "/canopy-font.kuf", 1920, 1080);
            text.begin_frame();
            for (int pass = 0; pass < 2; ++pass)
                for (int px = 10; px < 22; ++px) text.canvas_advance("ARM 12.6V", float(px));
            if (kestrel_ui::PerspectiveText::loaded_fonts() != 12)
                throw std::runtime_error("a size drawn in this frame was let go in the middle of it");
            for (int frame = 0; frame < 40; ++frame) {
                text.begin_frame();
                for (int px = 10; px < 14; ++px) text.canvas_advance("ARM 12.6V", float(px));
            }
            if (kestrel_ui::PerspectiveText::loaded_fonts() != 4)
                throw std::runtime_error("sizes no longer drawn were kept");
        }
        std::puts("OK");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
