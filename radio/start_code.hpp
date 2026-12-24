#pragma once
#include <cstddef>
#include <cstdint>

namespace radio {

// The first Annex-B start code (00 00 01, or 00 00 00 01 from its first zero)
// at or after `i` in the n bytes at b, with the byte after its 00 00 01 or
// 00 00 00 in the buffer too: i + 3 < n. If none, where to look on from once
// more bytes have come: no start code begins before that.
// A byte over 1 is in no start code, so none begins at it or the two before
// it: most of a slice goes by three bytes at a time.
inline size_t next_start_code(const uint8_t* b, size_t i, size_t n) {
    while (i + 3 < n) {
        if (b[i + 2] > 1) i += 3;
        else if (b[i] == 0 && b[i + 1] == 0 && (b[i + 2] == 1 || b[i + 3] == 1)) break;
        else i++;
    }
    return i;
}

}  // namespace radio
