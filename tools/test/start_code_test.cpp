// The search for Annex-B start codes (radio/start_code.hpp) finds what a look
// at every byte finds, whole or read by read from where the last one got to.
#include "radio/start_code.hpp"
#include <cstdio>
#include <random>
#include <vector>

static size_t every_byte(const std::vector<uint8_t>& b, size_t i, size_t n) {
    for (; i + 3 < n; i++)
        if (!b[i] && !b[i + 1] && (b[i + 2] == 1 || (!b[i + 2] && b[i + 3] == 1))) return i;
    return SIZE_MAX;
}

int main() {
    std::mt19937 r(1);
    int bad = 0;
    for (int round = 0; round < 20000; round++) {
        std::vector<uint8_t> b(r() % 64);
        const unsigned kinds = 2 + r() % 4;   // mostly zeros and ones, to hit the edges
        for (auto& x : b) x = (uint8_t)(r() % kinds);
        const size_t want = every_byte(b, 0, b.size());
        size_t i = 0;
        for (size_t n = 0; n <= b.size(); n++) {   // a byte more each time
            i = radio::next_start_code(b.data(), i, n);
            if (i + 3 < n) break;
        }
        const bool found = i + 3 < b.size();
        if (found != (want != SIZE_MAX) || (found && i != want)) bad++;
        i = radio::next_start_code(b.data(), 0, b.size());
        if ((i + 3 < b.size()) != (want != SIZE_MAX) || (want != SIZE_MAX && i != want)) bad++;
    }
    printf("start codes: %d wrong\n", bad);
    return bad != 0;
}
