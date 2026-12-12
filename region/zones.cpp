#include "region/zones.hpp"
#include "region/settings.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <cstring>
#include <unistd.h>

namespace zones {

namespace {
std::atomic<int>      g_sel{-1};
std::atomic<uint32_t> g_gen{0};
std::atomic<bool>     g_tz_pending{false};
std::string           g_tz_initial;        // the TZ the init script exported (time.conf)
// What glibc does with no TZ at all, as a value: TZ is then always in the
// environment, and a zone picked later replaces its value - which other
// threads' getenv can race safely - rather than adding or removing the
// variable, which moves the environment under them.
constexpr const char* kNoTz = ":/etc/localtime";
}

int            zone_count()     { return data::kZoneCount; }
const Zone&    zone(int i)      { return data::kZones[std::max(0, std::min(i, data::kZoneCount - 1))]; }
int            area_count()     { return data::kAreaCount; }
const char*    area_name(int a) { return (a >= 0 && a < data::kAreaCount) ? data::kAreas[a] : "--"; }
int            country_count()  { return data::kCountryCount; }
const Country& country(int c)   { return data::kCountries[std::max(0, std::min(c, data::kCountryCount - 1))]; }
const char*    tzdata_version() { return data::kTzdataVersion; }

int find(const std::string& name) {
    if (name.empty()) return -1;
    for (int i = 0; i < data::kZoneCount; i++)
        if (name == data::kZones[i].name) return i;
    for (int i = 0; i < data::kAliasCount; i++)
        if (name == data::kAliases[i].name) return data::kAliases[i].zone;
    return -1;
}

std::vector<int> countries_in(int area) {
    std::vector<int> v;
    for (int i = 0; i < data::kZoneCount; i++) {
        const Zone& z = data::kZones[i];
        if (z.area == area && (v.empty() || v.back() != z.country)) v.push_back(z.country);
    }
    return v;
}

std::vector<int> zones_in(int area, int c) {
    std::vector<int> v;
    for (int i = 0; i < data::kZoneCount; i++)
        if (data::kZones[i].area == area && data::kZones[i].country == c) v.push_back(i);
    return v;
}

namespace {

// The 5 cm amateur band per ITU region (Radio Regulations, Article 5: a
// secondary allocation): 5650-5850 MHz in Regions 1 and 3, to 5925 in Region 2.
const int kAmateurLo[4] = { 0, 5650, 5650, 5650 };
const int kAmateurHi[4] = { 0, 5850, 5925, 5850 };
const char* const kAmateurNote[4] = {
    "",
    "Amateur band, ITU Region 1 (Radio Regulations art. 5): with an amateur licence; national rules may narrow it",
    "Amateur band, ITU Region 2 (Radio Regulations art. 5): with an amateur licence; national rules may narrow it",
    "Amateur band, ITU Region 3 (Radio Regulations art. 5): with an amateur licence; national rules may narrow it",
};

std::atomic<bool> g_licensed{false};
Settings* g_settings = nullptr;   // load()'s: the zone and the licence are saved there

struct Range { int lo2, hi2, cap_mw; bool indoor; const char* note; };

// The country's licence-exempt lines, and with `amateur` its region's amateur band, in half-MHz.
int ranges_of(int c, bool amateur, Range* out, int cap) {
    int n = 0;
    const char* code = data::kCountries[c].code;
    for (int i = 0; i < data::kFpvRuleCount && n < cap; i++) {
        const FpvRule& r = data::kFpvRules[i];
        if (!strcmp(r.country, code))
            out[n++] = { r.lo_mhz * 2, r.hi_mhz * 2, r.cap_mw, r.indoor, r.note ? r.note : "" };
    }
    const int reg = data::kCountries[c].itu_region;
    if (amateur && reg >= 1 && reg <= 3 && n < cap)
        out[n++] = { kAmateurLo[reg] * 2, kAmateurHi[reg] * 2, 0, false, kAmateurNote[reg] };
    return n;
}

// Whether ranges r[0..n) cover [lo, hi] without a gap; their lowest known cap.
bool covers(const Range* r, int n, int lo, int hi, int& cap) {
    int x = lo;
    cap = 0;
    for (;;) {
        const Range* next = nullptr;
        for (int i = 0; i < n; i++)
            if (r[i].lo2 <= x && r[i].hi2 > x && (!next || r[i].hi2 > next->hi2)) next = &r[i];
        if (!next) return false;
        if (next->cap_mw > 0) cap = cap ? std::min(cap, next->cap_mw) : next->cap_mw;
        x = next->hi2;
        if (x >= hi) return true;
    }
}

// The range holding the centre, for the note; else the first one touched.
const Range* deciding(const Range* r, int n, int lo, int hi) {
    const int mid = (lo + hi) / 2;
    const Range* touched = nullptr;
    for (int i = 0; i < n; i++) {
        if (r[i].hi2 <= lo || r[i].lo2 >= hi) continue;
        if (r[i].lo2 <= mid && r[i].hi2 > mid) return &r[i];
        if (!touched) touched = &r[i];
    }
    return touched;
}

}  // namespace

bool has_rules(int c) {
    if (c < 0 || c >= data::kCountryCount) return false;
    if (data::kCountries[c].itu_region > 0) return true;
    for (int i = 0; i < data::kFpvRuleCount; i++)
        if (!strcmp(data::kFpvRules[i].country, data::kCountries[c].code)) return true;
    return false;
}

bool amateur_band(int region, int& lo_mhz, int& hi_mhz) {
    if (region < 1 || region > 3) return false;
    lo_mhz = kAmateurLo[region];
    hi_mhz = kAmateurHi[region];
    return true;
}

bool licensed() { return g_licensed.load(); }

void set_licensed(bool on) {
    if (on == g_licensed.load()) return;
    g_licensed = on;
    if (g_settings) g_settings->set(region::setting::amateur_licence, on);
}

Verdict judge(int c, int centre_mhz, int bw_mhz, bool licensed) {
    Verdict v;
    if (!has_rules(c)) return v;                   // kNoRules
    if (bw_mhz < 1) bw_mhz = 1;
    // In half-MHz, so a 5 MHz-wide channel's edges stay whole.
    const int lo = centre_mhz * 2 - bw_mhz, hi = centre_mhz * 2 + bw_mhz;
    Range r[32];
    int cap = 0;

    // Licence-exempt first.
    const int ne = ranges_of(c, false, r, 32);
    if (ne > 0 && covers(r, ne, lo, hi, cap)) {
        v.state = kAllowed;
        v.cap_mw = cap;
        const Range* d = deciding(r, ne, lo, hi);
        for (int i = 0; i < ne; i++)
            if (r[i].indoor && r[i].hi2 > lo && r[i].lo2 < hi) { v.state = kIndoor; d = &r[i]; break; }
        if (d) { v.note = d->note; v.rule_lo = d->lo2 / 2; v.rule_hi = d->hi2 / 2; }
        return v;
    }
    // Then with the amateur band: the licence decides.
    const int na = ranges_of(c, true, r, 32);
    if (na > ne && covers(r, na, lo, hi, cap)) {
        const Range& am = r[na - 1];
        v.state = licensed ? kAllowed : kLicence;
        v.amateur = true;
        v.note = am.note;
        v.rule_lo = am.lo2 / 2; v.rule_hi = am.hi2 / 2;
        return v;
    }
    v.state = kNotAllowed;
    return v;
}

bool usable(int c, int centre_mhz, int bw_mhz, bool licensed) {
    return judge(c, centre_mhz, bw_mhz, licensed).state == kAllowed;
}

int selected() { return g_sel.load(); }

int selected_country() {
    const int z = g_sel.load();
    return z >= 0 ? data::kZones[z].country : -1;
}

uint32_t generation() { return g_gen.load(); }

// The ZONE line of the updater's location file ("" when none or unreadable).
static std::string flasher_zone(const char* path) {
    std::string zone;
    if (FILE* f = path ? fopen(path, "r") : nullptr) {
        char line[256];
        while (fgets(line, sizeof line, f)) {
            const size_t n = strlen(line);
            if (n > 8 && !strncmp(line, "ZONE='", 6) && !strcmp(line + n - 2, "'\n")) {
                zone.assign(line + 6, n - 8);
                break;
            }
        }
        fclose(f);
        unlink(path);
    }
    return zone;
}

void load(Settings& settings, const char* location_file) {
    g_settings = &settings;
    g_licensed = settings.get(region::setting::amateur_licence);
    const char* t = getenv("TZ");
    g_tz_initial = t ? t : kNoTz;
    if (!t) setenv("TZ", kNoTz, 1);   // before any thread (see kNoTz)
    int z = find(settings.get(region::setting::time_zone));
    const std::string flashed = flasher_zone(location_file);
    if (z < 0 && find(flashed) >= 0) {
        z = find(flashed);
        settings.set(region::setting::time_zone, std::string(data::kZones[z].name));
        printf("time zone: %s, from the computer of the last flash\n", data::kZones[z].name);
    }
    g_sel = z;
    g_gen++;
    // Not set: the TZ the init script exported (time.conf) stays in force.
    if (z >= 0) {
        setenv("TZ", data::kZones[z].posix, 1);
        tzset();
        printf("time zone: %s (%s, %s)\n", data::kZones[z].name,
               data::kCountries[data::kZones[z].country].code, data::kZones[z].posix);
    } else {
        // Run 57: NOT SET was silent, and on the P1 receivers (no TZ
        // exported, no /etc/localtime) it means UTC filenames - which
        // read as a clock hours out, not as a zone never picked.
        printf("time zone: not set (clock and filenames in %s)\n",
               g_tz_initial == kNoTz ? "UTC" : g_tz_initial.c_str());
    }
    // Run 57: the wall clock itself was never said at boot. A battery
    // clock never set (or dead) dates every recording and SD log years
    // wrong and nothing named it; the zone only offsets a clock that
    // has to be right first (battery RTC, or the Flasher's Sync time).
    {
        const time_t now = time(nullptr);
        struct tm lt;
        localtime_r(&now, &lt);
        char stamp[32];
        strftime(stamp, sizeof stamp, "%Y-%m-%d %H:%M:%S %Z", &lt);
        if (clock_plausible(lt.tm_year + 1900))
            printf("clock: %s\n", stamp);
        else
            printf("clock: WARNING %s - the clock is not set, recording and log "
                   "names will be wrong; sync the time from the fpvOS Flasher\n", stamp);
        fflush(stdout);
    }
}

void select(int z) {
    if (z < -1 || z >= data::kZoneCount) return;
    if (z == g_sel.load()) return;
    g_sel = z;
    g_gen++;
    if (g_settings) g_settings->set(region::setting::time_zone, std::string(z >= 0 ? data::kZones[z].name : ""));
    g_tz_pending = true;
}

bool apply_pending_tz() {
    if (!g_tz_pending.exchange(false)) return false;
    const int z = g_sel.load();
    if (z >= 0) {
        setenv("TZ", data::kZones[z].posix, 1);
        printf("time zone: %s (%s)\n", data::kZones[z].name, data::kZones[z].posix);
    } else {
        // Not set again: back to what the init script exported.
        setenv("TZ", g_tz_initial.c_str(), 1);
        printf("time zone: not set (TZ from time.conf)\n");
    }
    tzset();
    fflush(stdout);
    return true;
}

}  // namespace zones
