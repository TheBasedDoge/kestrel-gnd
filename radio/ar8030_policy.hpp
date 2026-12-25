#pragma once
// Apply the same persisted link policy in both receiver launchers.
#include "radio/ar8030_config.hpp"
#include "system/air/bandwidth.hpp"
#include "radio/settings.hpp"

inline void ar8030_load_policy(Ar8030Config& cfg, Settings& settings, int default_bw_mhz = 40) {
    const int bw = settings.get(Setting<int>{radio::setting::ar8030_max_bw_mhz.key, default_bw_mhz});
    cfg.max_bw_mhz = ar_maxbw_valid(bw) ? bw : default_bw_mhz;
    const int mcs = settings.get(radio::setting::ar8030_max_mcs);
    cfg.max_mcs = mcs >= 0 && mcs <= 11 ? mcs : -1;
    cfg.steady = settings.get(radio::setting::ar8030_steady) == 1 ? 1 : 0;
    cfg.bw_auto = settings.get(radio::setting::ar8030_bw_auto) == 1 ? 1 : 0;
    cfg.chan_hop = settings.get(radio::setting::ar8030_chan_hop) == 1 ? 1 : 0;
    const int fixed = settings.get(radio::setting::ar8030_chan_mhz);
    cfg.chan_fixed_mhz = fixed >= 2000 && fixed <= 7000 ? fixed : 0;
    // RADIO > Link Profile: the radio config's profile sent at link-up
    // (out of range: BALANCED).
    const int profile = settings.get(radio::setting::ar8030_link_profile);
    cfg.link_profile = profile >= 0 && profile <= 2 ? profile : 1;
    // RADIO > Radio Frame, the TDD frame asked at link-up: 2 short where it
    // was picked, else standard. Here for every receiver, not in one box's
    // options.
    cfg.frame_mode = settings.get(radio::setting::ar8030_frame_mode) == 2 ? 2 : 0;
}

namespace radio {
// The bandwidth a channel is judged at against the country's band: 20 MHz,
// or the cap where it is narrower. 40 MHz is only for very close range, and a
// channel judged at the link's bandwidth of the moment was picked at 20 MHz
// and rejected once the link had widened (CA: 5839 MHz, then moved).
inline int region_bw_mhz(int max_bw_mhz) {
    return max_bw_mhz > 0 && max_bw_mhz < 20 ? max_bw_mhz : 20;
}
}
