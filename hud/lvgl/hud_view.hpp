#pragma once
#include "hud_buffer.hpp"
#include "hud_renderer.hpp"
#include "perspective_text.hpp"
#include "lvgl.h"

namespace kestrel_ui {
// Passive LVGL View: it draws HudData exactly as provided. No Model, backend,
// input socket, telemetry parsing, command path or framebuffer access.
class HudView final : public HudRenderer {
public:
    HudView(int width, int height, const std::string& assets);
    ~HudView() override;
    const hud_ipc::Layout& layout() const override { return layout_; }
    void render(const HudData& data, HudBuffer& buffer, uint32_t slot) override;
    size_t cache_bytes() const override { return text_.cached_bytes(); }
    uint64_t rasters() const override { return text_.rasterizations(); }
    uint32_t reused_regions() const override { return reused_; }
    // data as this View draws it: what it leaves out (the metrics are the
    // Vector HUD's alone) cleared, each track's level as its blocks show it.
    // Two that come out the same are the same picture.
    static HudData drawn(HudData data);
private:
    struct Asset {
        std::vector<uint8_t> pixels;
        lv_image_dsc_t image{};
        int x = 0, y = 0;
        void load(const std::string& path, int width, int height);
    } assets_[2];
    int width_, height_;
    hud_ipc::Layout layout_;
    PerspectiveText text_;
    HudData data_;
    // As VectorHud: a region whose inputs are those of the frame before is
    // copied from it, not drawn again.
    std::array<std::vector<uint8_t>, 3> signatures_;
    const HudBuffer* last_buffer_ = nullptr;
    int previous_slot_ = -1;
    uint32_t reused_ = 0;
    std::vector<uint8_t> signature(size_t region) const;
    static constexpr int kUpperBlocks = 20;
    static constexpr int lower_blocks(bool left) { return left ? 20 : 7; }
    lv_obj_t* screen_ = nullptr;
    std::array<lv_obj_t*, 3> objects_{};
    static void draw_event(lv_event_t* event);
    void panel(lv_layer_t* layer, bool left);
    void status(lv_layer_t* layer);
    void track(lv_layer_t* layer, bool left, float start, float end, float y, float height,
               int segments, float level, const float* rgb, float alpha, float block);
};
} // namespace kestrel_ui
