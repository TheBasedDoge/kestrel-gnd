// Settings single-source tranche 1 (system/air/
// setting_descriptors.hpp): the six enum-domain VIDEO rows
// (bytecap, strip_overlap, e2e_ts, queue_reorder, predict_mcs,
// decode_defer) enumerated from the descriptor, asserted
// identity through Model::post (normalize) / Model::save /
// link-bound apply, golden-pinned against hand-written
// expected key/default/menu/capability/wire/domain values (so
// a wrong descriptor flag cannot pass by construction), plus
// the boot fixture, the bytecap capability pairing matrix,
// and the air-header regen diff gate mechanism
// (tools/gen_setting_domains.py --check; the checked-in air
// header itself is gated by running that command against
// <kestrel-air>/src/setting_domains_air.h - see descriptor).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <unistd.h>

#include "base/prune88.hpp"
#include "base/settings.hpp"
#include "radio/ar8030_sky.hpp"
#include "radio/model.hpp"
#include "radio/settings.hpp"
#include "system/air/encoder.hpp"
#include "system/air/setting_descriptors.hpp"

namespace sd = air::setting_desc;
static int fails;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
static bool eq(const char* a, const char* b) {
    return a && b && std::strcmp(a, b) == 0;
}

// Golden pins: hand-written, independent of the descriptor.
struct Golden {
    sd::Id id;
    const char* id_name;
    const char* menu_id;
    const char* key;
    int def;
    const char* capability;  // nullptr = ground-only
    sd::Visibility visibility;
    int cam_field;
    int sky_cmd;
    bool actuates;
    std::vector<std::pair<int, const char*>> domain;
};
static const Golden kGolden[] = {
    {sd::Id::ByteCap, "byte_cap", "Byte Cap", "ar8030_byte_cap", 0,
     "bytecap", sd::Visibility::AlwaysHeld, radio::CAM_BYTE_CAP, 0x5e, true,
     {{0, "OFF"}, {1, "SOFT"}, {2, "HARD"}}},
    {sd::Id::StripOverlap, "strip_overlap", "Strip Overlap",
     "ar8030_strip_overlap", 0, "stripoverlap", sd::Visibility::AlwaysHeld,
     radio::CAM_STRIP_OVERLAP, 0x5a, true,
     {{0, "16"}, {1, "8"}, {2, "0"}}},
    {sd::Id::E2eTs, "e2e_ts", "E2E Timestamps", "ar8030_e2e_ts", 0,
     nullptr, sd::Visibility::AlwaysHeld, -1, -1, false,
     {{0, "OFF"}, {1, "LOG"}, {2, "OSD"}}},
    {sd::Id::QueueReorder, "queue_reorder", "Queue Reorder",
     "ar8030_queue_reorder", 0, "qreorder", sd::Visibility::Capability,
     radio::CAM_QUEUE_REORDER, 0x5c, false,
     {{0, "OFF"}, {1, "SHADOW"}}},
    {sd::Id::PredictMcs, "predict_mcs", "Predictive MCS",
     "ar8030_predict_mcs", 0, "predict", sd::Visibility::Capability,
     radio::CAM_PREDICT, 0x5d, false,
     {{0, "OFF"}, {1, "SHADOW"}}},
    {sd::Id::DecodeDefer, "decode_defer", "Decode Defer",
     "ar8030_decode_defer", 0, nullptr, sd::Visibility::AlwaysHeld,
     -1, -1, false, {{0, "OFF"}, {1, "SHADOW"}}},
};

static const Setting<int>& setting_for(sd::Id id) {
    namespace rs = radio::setting;
    switch (id) {
        case sd::Id::ByteCap: return rs::ar8030_byte_cap;
        case sd::Id::StripOverlap: return rs::ar8030_strip_overlap;
        case sd::Id::E2eTs: return rs::ar8030_e2e_ts;
        case sd::Id::QueueReorder: return rs::ar8030_queue_reorder;
        case sd::Id::PredictMcs: return rs::ar8030_predict_mcs;
        case sd::Id::DecodeDefer: return rs::ar8030_decode_defer;
    }
    return rs::ar8030_byte_cap;
}

static radio::Command command_for(sd::Id id, int v) {
    using namespace radio::cmd;
    switch (id) {
        case sd::Id::ByteCap: return ByteCap{v};
        case sd::Id::StripOverlap: return StripOverlap{v};
        case sd::Id::E2eTs: return E2eTs{v};
        case sd::Id::QueueReorder: return QueueReorder{v};
        case sd::Id::PredictMcs: return PredictMcs{v};
        case sd::Id::DecodeDefer: return DecodeDefer{v};
    }
    return ByteCap{v};
}
static int value_of(sd::Id id, const radio::Command& c) {
    using namespace radio::cmd;
    switch (id) {
        case sd::Id::ByteCap: return std::get<ByteCap>(c).profile;
        case sd::Id::StripOverlap: return std::get<StripOverlap>(c).profile;
        case sd::Id::E2eTs: return std::get<E2eTs>(c).mode;
        case sd::Id::QueueReorder: return std::get<QueueReorder>(c).profile;
        case sd::Id::PredictMcs: return std::get<PredictMcs>(c).profile;
        case sd::Id::DecodeDefer: return std::get<DecodeDefer>(c).mode;
    }
    return -999;
}

struct FakeLink : radio::Link {
    std::vector<radio::Command> applied;
    void run() override {}
    void apply(const radio::Command& c) override { applied.push_back(c); }
    radio::State held() const override { return {}; }
};

static std::string read_file(const std::string& path) {
    std::ifstream in(path);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

int main() {
    // Sky codes golden-pinned at their definition site too.
    CHECK(sky::CMD_KA_BYTE_CAP == 0x5e && sky::CMD_KA_STRIP_OVERLAP == 0x5a &&
          sky::CMD_KA_QUEUE_REORDER == 0x5c && sky::CMD_KA_PREDICT == 0x5d);
    CHECK(sd::kDescriptorCount == 6);

    // Menu tables derived in encoder.hpp, per descriptor.
    struct Menu { const int* vals; const char* const* labels; int count; };
    const Menu menus[] = {
        {air::kArByteCapVals, air::kArByteCapLabels, air::kArByteCapCount},
        {air::kArStripOverlapVals, air::kArStripOverlapLabels,
         air::kArStripOverlapCount},
        {air::kArE2eTsVals, air::kArE2eTsLabels, air::kArE2eTsCount},
        {air::kArQueueReorderVals, air::kArQueueReorderLabels,
         air::kArQueueReorderCount},
        {air::kArPredictMcsVals, air::kArPredictMcsLabels,
         air::kArPredictMcsCount},
        {air::kArDecodeDeferVals, air::kArDecodeDeferLabels,
         air::kArDecodeDeferCount},
    };

    Settings settings;  // no file: nothing written
    radio::Model model(settings);
    struct Posted { sd::Id id; int want; };
    std::vector<Posted> posted;

    for (size_t gi = 0; gi < sizeof(kGolden) / sizeof(kGolden[0]); ++gi) {
        const Golden& g = kGolden[gi];
        const sd::Descriptor& d = sd::by_id(g.id);
        CHECK(&d == &sd::kDescriptors[gi]);
        CHECK(eq(d.id_name, g.id_name) && eq(d.menu_id, g.menu_id) &&
              eq(d.label, g.menu_id) && eq(d.settings_key, g.key) &&
              d.default_value == g.def && d.visibility == g.visibility &&
              d.cam_field == g.cam_field && d.sky_cmd == g.sky_cmd &&
              d.actuates == g.actuates &&
              d.coercion == sd::Coercion::IdentityElseLoud0 &&
              d.migration && d.migration[0]);
        CHECK((d.capability == nullptr) == (g.capability == nullptr));
        if (g.capability) CHECK(eq(d.capability, g.capability));
        // Hand-written Setting<> agrees on key + default.
        CHECK(eq(setting_for(g.id).key, g.key) &&
              setting_for(g.id).def == g.def);
        CHECK(d.domain_count == static_cast<int>(g.domain.size()));
        CHECK(menus[gi].count == d.domain_count);
        for (int i = 0; i < d.domain_count && i < (int)g.domain.size(); ++i) {
            CHECK(d.domain[i].value == g.domain[i].first &&
                  eq(d.domain[i].label, g.domain[i].second));
            CHECK(menus[gi].vals[i] == g.domain[i].first &&
                  eq(menus[gi].labels[i], g.domain[i].second));
        }
        // Identity through Model::post (normalize) + save, for
        // every domain value enumerated from the descriptor.
        for (int i = 0; i < d.domain_count; ++i) {
            const int v = d.domain[i].value;
            const auto m = model.post(command_for(g.id, v));
            if (value_of(g.id, m.c) != v ||
                settings.get(setting_for(g.id)) != v) {
                ++fails;
                std::printf("IDENTITY FAIL %s menu=%d posted=%d saved=%d\n",
                            g.id_name, v, value_of(g.id, m.c),
                            settings.get(setting_for(g.id)));
            }
            posted.push_back({g.id, v});
        }
        // Garbage coerces to 0 posted+saved, never to a
        // non-zero cell (bytecap never HARD, overlap never 0-rows).
        for (int v : {-1, 3, 99}) {
            const auto m = model.post(command_for(g.id, v));
            CHECK(value_of(g.id, m.c) == 0 &&
                  settings.get(setting_for(g.id)) == 0);
            posted.push_back({g.id, 0});
        }
    }
    // Link-bound: every posted command reaches Link::apply
    // with the identical value, in order.
    FakeLink link;
    model.take_commands(link);
    CHECK(link.applied.size() == posted.size());
    if (link.applied.size() == posted.size())
        for (size_t i = 0; i < posted.size(); ++i)
            CHECK(value_of(posted[i].id, link.applied[i]) == posted[i].want);

    // Boot fixture via boot_validate (bytecap + overlap named
    // in the tranche; all six checked): stored garbage -> 0
    // loud, domain values persist quiet.
    for (const Golden& g : kGolden) {
        const sd::Descriptor& d = sd::by_id(g.id);
        for (int v : {-1, 3, 99}) {
            const auto r = sd::boot_validate(d, v);
            CHECK(r.value == 0 && r.loud);
        }
        for (int i = 0; i < d.domain_count; ++i) {
            const auto r = sd::boot_validate(d, d.domain[i].value);
            CHECK(r.value == d.domain[i].value && !r.loud);
        }
    }
    // Legacy bytecap 1 -> SOFT (in-domain, persists; loudness
    // is the migration note + existing ascent boot line).
    {
        const sd::Descriptor& bc = sd::by_id(sd::Id::ByteCap);
        const auto r = sd::boot_validate(bc, 1);
        CHECK(r.value == 1 && eq(sd::label_for(bc, r.value), "SOFT"));
        CHECK(std::strstr(bc.migration, "SHADOW") &&
              std::strstr(bc.migration, "SOFT"));
    }
    // Overlap 1/2 persist through the actual boot path
    // (prune88::resolve), garbage rewrites to 0 counted.
    for (int v : {0, 1, 2}) {
        prune88::Stored s;
        s.strip_overlap = v;
        const auto r = prune88::resolve(s);
        CHECK(r.value.strip_overlap == v && r.rewrites == 0);
    }
    {
        prune88::Stored s;
        s.strip_overlap = 7;
        const auto r = prune88::resolve(s);
        CHECK(r.value.strip_overlap == 0 && r.rewrites > 0);
    }

    // Capability pairing matrix, ground side (bytecap; token
    // unchanged, both-flash declaration is the coordinator's).
    {
        const sd::Descriptor& bc = sd::by_id(sd::Id::ByteCap);
        CHECK(eq(bc.capability, "bytecap"));
        // Absent: held-loud, OFF reachable, SOFT/HARD (and OFF)
        // not sent as running.
        CHECK(sd::held_loud(bc, false) && !sd::held_loud(bc, true));
        CHECK(sd::menu_reachable(bc, false));
        CHECK(sd::in_domain(bc, 0));
        for (int v : {0, 1, 2})
            CHECK(!sd::may_send_as_running(bc, false, v));
        // Present: identity send for the whole domain.
        for (int i = 0; i < bc.domain_count; ++i)
            CHECK(sd::may_send_as_running(bc, true, bc.domain[i].value));
        CHECK(!sd::may_send_as_running(bc, true, 99));
        // Capability-gated shadow rows do not list absent;
        // ground-only rows never send.
        CHECK(!sd::menu_reachable(sd::by_id(sd::Id::QueueReorder), false));
        CHECK(sd::menu_reachable(sd::by_id(sd::Id::QueueReorder), true));
        CHECK(!sd::may_send_as_running(sd::by_id(sd::Id::E2eTs), true, 1));
        CHECK(!sd::may_send_as_running(sd::by_id(sd::Id::DecodeDefer), true, 1));
    }
    // The held-loud menu text + capability parse that the
    // matrix describes still exist at their hand-code sites.
#ifdef KESTREL_SOURCE_DIR
    {
        const std::string root = KESTREL_SOURCE_DIR;
        const std::string rc = read_file(root + "/hud/lvgl/receiver_controls.cpp");
        CHECK(rc.find("HELD not-running: unlinked or air capability bytecap absent") !=
              std::string::npos);
        CHECK(rc.find("HELD not-running: unlinked or air capability stripoverlap absent") !=
              std::string::npos);
        const std::string la = read_file(root + "/radio/ar8030_link_air.cpp");
        CHECK(la.find("e.first == \"bytecap\" && e.second == \"1\"") !=
              std::string::npos);
    }
#endif

    // Regen diff gate mechanism: script generates from the
    // descriptor, --check passes on its own output and fails
    // loud on a tampered copy. (Gating the checked-in air
    // header is the same --check against that path.)
#ifdef KESTREL_SOURCE_DIR
    {
        const std::string root = KESTREL_SOURCE_DIR;
        const std::string tmp = "/tmp/setting_domains_test_" +
                                std::to_string(::getpid()) + ".h";
        const std::string gen = "python3 " + root +
            "/tools/gen_setting_domains.py --out " + tmp + " >/dev/null";
        CHECK(std::system(gen.c_str()) == 0);
        const std::string generated = read_file(tmp);
        for (const Golden& g : kGolden) {
            CHECK(generated.find(std::string("ka_setting_") + g.id_name +
                                 "_vals") != std::string::npos);
            CHECK(generated.find(g.key) != std::string::npos);
        }
        CHECK(generated.find("KA_SETTING_BYTE_CAP_SKY_CMD 0x5e") !=
              std::string::npos);
        const std::string check = "python3 " + root +
            "/tools/gen_setting_domains.py --check --out " + tmp +
            " >/dev/null";
        CHECK(std::system(check.c_str()) == 0);
        { std::ofstream out(tmp, std::ios::app); out << "/* tamper */\n"; }
        CHECK(std::system((check + " 2>/dev/null").c_str()) != 0);
        std::remove(tmp.c_str());
    }
#endif

    std::printf("setting_descriptors_test: %zu descriptors, %zu posted, %d fails\n",
                sizeof(kGolden) / sizeof(kGolden[0]), posted.size(), fails);
    return fails != 0;
}
