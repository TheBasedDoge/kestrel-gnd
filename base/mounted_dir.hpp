#pragma once
// A recordings dir is on a mounted partition iff its device
// differs from the root filesystem device. Ancestor walk:
// /mnt/sd/fpvos/recordings is on the card mounted at /mnt/sd
// even though its parent shares the card device (run101
// adversarial: parent-dev check rejected every nested dir).
#include <string>
#include <sys/stat.h>
namespace mounted_dir {
inline bool on_mounted_partition(const std::string& dir) {
    struct stat root{}; if (stat("/", &root) != 0) return false;
    std::string p = dir;
    while (!p.empty()) {
        struct stat st{};
        if (stat(p.c_str(), &st) == 0)
            return st.st_dev != root.st_dev;
        auto slash = p.find_last_of('/');
        if (slash == std::string::npos || slash == 0) break;
        p.erase(slash);
    }
    return false;
}
inline bool ensure_dir(const std::string& dir) {
    // mkdir -p, only after mount check by caller.
    std::string p;
    for (size_t i = 0; i <= dir.size(); ++i) {
        if (i == dir.size() || dir[i] == '/') {
            if (!p.empty() && p != "/") mkdir(p.c_str(), 0755);
        }
        if (i < dir.size()) p += dir[i];
    }
    struct stat st{};
    return stat(dir.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}
}  // namespace mounted_dir
