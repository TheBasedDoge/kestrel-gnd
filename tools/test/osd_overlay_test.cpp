// OSD Overlay price cell (display/osd_overlay.hpp, run 69):
// ON default = today; OFF disables the plane in Live only -
// any UI scene forces it back so the menu is always reachable.
#include "display/osd_overlay.hpp"

#include <cstdio>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main() {
    using display::osd_overlay_effective;
    CHECK(osd_overlay_effective(true, false));    // ON, flying: today
    CHECK(osd_overlay_effective(true, true));     // ON, menu: today
    CHECK(!osd_overlay_effective(false, false));  // OFF, flying: the cell
    CHECK(osd_overlay_effective(false, true));    // OFF, menu: recoverable

    printf("osd_overlay_test: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
