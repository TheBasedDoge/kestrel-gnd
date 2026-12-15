#pragma once
// main()'s own settings (see Setting, base/settings.hpp). The command line
// overrides them for its run only.

#include <string>

#include "base/settings.hpp"

namespace app::setting {

inline constexpr Setting<std::string> decoder_name{"decoder_name", "rkmpp"};

}  // namespace app::setting
