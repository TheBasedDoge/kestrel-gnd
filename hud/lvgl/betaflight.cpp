#include "betaflight.hpp"
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
namespace kestrel_ui {
BetaflightAtlas::BetaflightAtlas(const std::string& path) {
    // Prefer a read-only mmap: the atlas is a build-time raster baked into
    // the loop-mounted runtime squashfs, and the glyphs are only ever read
    // (draw() is const; LVGL never writes the source buffer), so a PROT_READ
    // mapping is safe. Squashfs pages decompress on demand and are
    // reclaimable file pages — the 3.8 MiB never becomes anonymous heap
    // when no Betaflight FC is ever connected, and fault-in is exactly the
    // glyphs actually drawn. Falls back to the heap read when mmap fails.
    const int fd = ::open(path.c_str(), O_RDONLY);
    if (fd >= 0) {
        struct stat st{};
        if (::fstat(fd, &st) == 0 && st.st_size >= 16) {
            const size_t size = size_t(st.st_size);
            const void* map = ::mmap(nullptr, size, PROT_READ, MAP_PRIVATE, fd, 0);
            if (map != MAP_FAILED) {
                const auto* bytes = static_cast<const uint8_t*>(map);
                auto word = [&](int at) { return unsigned(bytes[at]) | unsigned(bytes[at + 1]) << 8 |
                    unsigned(bytes[at + 2]) << 16 | unsigned(bytes[at + 3]) << 24; };
                const bool header_ok = std::memcmp(bytes, "KBF1", 4) == 0 && word(12) == 512 &&
                    ((word(4) == 36 && word(8) == 54) || (word(4) == 24 && word(8) == 36));
                const size_t need = header_ok ? 16 + size_t(512) * word(4) * word(8) * 4 : 0;
                if (header_ok && size == need) {
                    glyph_width_ = int(word(4)); glyph_height_ = int(word(8));
                    mapping_ = map; mapping_size_ = size;
                    const auto* px = bytes + 16;
                    for (size_t i = 0; i < glyphs_.size(); ++i) {
                        auto& g = glyphs_[i]; g.header.magic = LV_IMAGE_HEADER_MAGIC; g.header.cf = LV_COLOR_FORMAT_ARGB8888;
                        g.header.w = glyph_width_; g.header.h = glyph_height_; g.header.stride = glyph_width_ * 4;
                        g.data_size = glyph_width_ * glyph_height_ * 4;
                        g.data = px + i * size_t(glyph_width_) * glyph_height_ * 4;
                    }
                    ::close(fd);
                    return;
                }
                ::munmap(const_cast<void*>(map), size);
            }
        }
        ::close(fd);
    }
    std::ifstream in(path,std::ios::binary);
    if(!in){ std::fprintf(stderr,"betaflight atlas: %s missing, Betaflight OSD glyphs unavailable\n",path.c_str()); return; }
    uint8_t header[16]{};
    auto word=[&](int at){return unsigned(header[at])|unsigned(header[at+1])<<8|unsigned(header[at+2])<<16|unsigned(header[at+3])<<24;};
    if(!in.read(reinterpret_cast<char*>(header),16) || std::memcmp(header,"KBF1",4) || word(12)!=512 ||
       !((word(4)==36 && word(8)==54) || (word(4)==24 && word(8)==36)))
        throw std::runtime_error("Invalid Betaflight glyph atlas");
    glyph_width_=int(word(4));glyph_height_=int(word(8));
    pixels_.resize(512*glyph_width_*glyph_height_);
    if(!in.read(reinterpret_cast<char*>(pixels_.data()),pixels_.size()*4) || in.peek()!=std::char_traits<char>::eof())
        throw std::runtime_error("Truncated Betaflight glyph atlas");
    for(size_t i=0;i<glyphs_.size();++i) {
        auto& g=glyphs_[i];g.header.magic=LV_IMAGE_HEADER_MAGIC;g.header.cf=LV_COLOR_FORMAT_ARGB8888;
        g.header.w=glyph_width_;g.header.h=glyph_height_;g.header.stride=glyph_width_*4;
        g.data_size=glyph_width_*glyph_height_*4;g.data=reinterpret_cast<const uint8_t*>(pixels_.data()+i*glyph_width_*glyph_height_);
    }
}
BetaflightAtlas::~BetaflightAtlas() {
    if (mapping_) ::munmap(const_cast<void*>(mapping_), mapping_size_);
}
void BetaflightAtlas::draw(lv_layer_t* layer,const std::array<uint16_t,1060>& grid,int width,int height) const {
    if(!available())return;
    for(int row=0;row<20;++row) for(int col=0;col<53;++col) {
        const unsigned glyph=grid[row*53+col];if(!glyph || glyph==32 || glyph>=glyphs_.size())continue;
        lv_draw_image_dsc_t d;lv_draw_image_dsc_init(&d);d.src=&glyphs_[glyph];
        d.scale_x=width*36*256/(1920*glyph_width_);d.scale_y=height*54*256/(1080*glyph_height_);d.pivot={0,0};
        const int x=(6+col*36)*width/1920,y=row*54*height/1080;
        lv_area_t area{x,y,x+glyph_width_-1,y+glyph_height_-1};lv_draw_image(layer,&d,&area);
    }
}
}
