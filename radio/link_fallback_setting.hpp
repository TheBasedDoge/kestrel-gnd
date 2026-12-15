#pragma once
// Run108 rename migration for VIDEO > Link Fallback. The selection
// values did not change (0 OFF, 1 AUTO, 2 LOCK R0); only the persisted
// key did. Migration runs before link config is read: a stored legacy
// selection is copied to the new key, the legacy key is removed, and
// the file is flushed. If both keys exist the valid new key wins; a
// valid legacy value rescues an invalid new key. Otherwise invalid
// stored text/value becomes OFF loud at the caller, never a guessed
// AUTO/LOCK R0. The legacy key declaration in radio/settings.hpp is a
// migration tombstone only; no menu/model/link path reads it.

#include "base/settings.hpp"
#include "radio/settings.hpp"

namespace radio {

struct LinkFallbackSettingMigration {
    int value = 0;
    bool changed = false;
    bool flushed = true;
    bool legacy_present = false;
    bool new_present = false;
    bool invalid_legacy = false;
    bool invalid_new = false;
};

inline LinkFallbackSettingMigration migrate_link_fallback_setting(Settings& settings) {
    namespace setting = radio::setting;
    LinkFallbackSettingMigration result;
    result.new_present = settings.has_key(setting::ar8030_link_fallback_mode.key);
    result.legacy_present = settings.has_key(setting::ar8030_race_mode_legacy.key);

    auto valid_text = [](const std::string& text) {
        return text == "0" || text == "1" || text == "2";
    };
    if (result.new_present)
        result.invalid_new = !valid_text(settings.text(setting::ar8030_link_fallback_mode));
    if (result.legacy_present)
        result.invalid_legacy = !valid_text(settings.text(setting::ar8030_race_mode_legacy));

    if (result.new_present && !result.invalid_new)
        result.value = settings.get(setting::ar8030_link_fallback_mode);
    else if (result.legacy_present && !result.invalid_legacy)
        result.value = settings.get(setting::ar8030_race_mode_legacy);
    else
        result.value = 0;

    if ((!result.new_present && result.legacy_present) ||
        (result.new_present && result.invalid_new)) {
        settings.set(setting::ar8030_link_fallback_mode, result.value);
        result.changed = true;
    }
    if (result.legacy_present) {
        settings.remove(setting::ar8030_race_mode_legacy);
        result.changed = true;
    }
    if (result.changed) result.flushed = settings.flush();
    return result;
}

}  // namespace radio
