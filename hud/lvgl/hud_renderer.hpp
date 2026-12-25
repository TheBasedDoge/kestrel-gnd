#pragma once
#include "hud_buffer.hpp"
#include <memory>

namespace kestrel_ui {
enum class HudStyle { Canopy, Vector };
inline const char* hud_style_name(HudStyle s) { return s == HudStyle::Vector ? "vector" : "canopy"; }
class HudRenderer {
public:
    virtual ~HudRenderer() = default;
    virtual const hud_ipc::Layout& layout() const = 0;
    virtual void render(const HudData& data, HudBuffer& buffer, uint32_t slot) = 0;
    virtual size_t cache_bytes() const = 0;
    virtual uint64_t rasters() const = 0;
    // The regions the last render() copied from the frame before (their inputs
    // were the same): their pixels need no comparing.
    virtual uint32_t reused_regions() const { return 0; }
};
std::unique_ptr<HudRenderer> make_hud_renderer(HudStyle style, int width, int height, const std::string& assets);
} // namespace kestrel_ui
