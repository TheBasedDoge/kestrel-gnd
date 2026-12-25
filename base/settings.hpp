#pragma once

#include "base/bus.hpp"

#include <string>
#include <map>
#include <mutex>
#include <vector>
#include <condition_variable>
#include <thread>
#include <chrono>
#include <cstdint>

// One setting: its key in the settings file, its type and its default. Each
// part declares its own, once, in its settings header (<part>/settings.hpp),
// as a constexpr - no code, nothing made at start; together they are every
// key the file can hold, and a part can name only its own and those of the
// parts it is built on. A text setting's default is a C string there.
template <typename T> struct SettingDefault { using type = T; };
template <> struct SettingDefault<std::string> { using type = const char*; };
template <typename T> struct SettingValue { using type = T; };   // set()'s, not deduced from it
template <typename T>
struct Setting {
    const char* key;
    typename SettingDefault<T>::type def;
};
// A key with a name made at run time (one per screen, per air unit, per
// video mode): a function in the settings header makes it.
template <typename T>
struct MadeSetting {
    std::string key;
    T def;
};

// The settings file. main() makes the one there is and hands it to each part
// that keeps settings; nothing reaches for it.
class Settings {
public:
    Settings() {}
    ~Settings();
    Settings(const Settings&) = delete;
    Settings& operator=(const Settings&) = delete;

    // What load() found, for the boot log and the host test: whether
    // the file was there at all, how many keys it held, and how many
    // lines were malformed (no colon - dropped, and gone for good at
    // the next save, which rewrites the whole map) or duplicates
    // (the last one wins). Run 45: before, all of that was silent, so
    // a hand-edited file that stopped applying looked like a setting
    // that would not stick.
    struct LoadReport {
        bool opened = false;
        int keys = 0;
        int malformed = 0;
        int duplicates = 0;
        // Run 55: why an existing file could not be read ("" when it
        // was read, or simply not there yet). While set, writes are
        // refused: saving defaults over a file that was never read
        // would erase every setting it holds.
        std::string error;
    };
    LoadReport load(const std::string& filename);
    // Writes the file now if a change is not on disk yet. set() only queues the
    // write, so anything about to restart the app, or hand over to a script
    // or process that reads the file, calls this first.
    bool flush();  // true: on disk (run93 readback gate)
    bool has_key(const std::string& key);
    void remove_key(const std::string& key);  // scrub exact keys run93
    // Every setting as the file holds it, "key: value" a line, sorted.
    std::string all_text();

    // Each takes a Setting or a MadeSetting.
    template <template <typename> class S, typename T>
    T get(const S<T>& s) { return read(s.key, T(s.def)); }

    // The value is live at once; the file follows from a background writer
    // within ~200 ms (a burst of changes is one write), so a caller on a
    // real-time thread never waits on the filesystem.
    template <template <typename> class S, typename T>
    void set(const S<T>& s, const typename SettingValue<T>::type& v) { set_text(s.key, write(v)); }
    template <template <typename> class S, typename T>
    void remove(const S<T>& s) { remove_key(s.key); }   // saves, like set()

    // The value as the file holds it, "" when it holds none: for a setting
    // read in an older form of its own once (hud_reactivity), or written in a
    // form of its own (a period to the thousandth of a microsecond).
    template <template <typename> class S, typename T>
    std::string text(const S<T>& s) { return getString(s.key, ""); }
    template <template <typename> class S, typename T>
    void set_text(const S<T>& s, const std::string& v) { set_text(s.key, v); }

private:
    int read(const std::string& key, int def) { return getInt(key, def); }
    bool read(const std::string& key, bool def) { return getBool(key, def); }
    float read(const std::string& key, float def) { return getFloat(key, def); }
    std::string read(const std::string& key, const std::string& def) { return getString(key, def); }
    static std::string write(int v) { return std::to_string(v); }
    static std::string write(bool v) { return v ? "true" : "false"; }
    static std::string write(float v) { return std::to_string(v); }
    static std::string write(const std::string& v) { return v; }

    std::string getString(const std::string& key, const std::string& def);
    int getInt(const std::string& key, int def);
    bool getBool(const std::string& key, bool def);
    float getFloat(const std::string& key, float def);
    void set_text(const std::string& key, const std::string& value);

    // A change made: mark_dirty() with _mutex held, then wake_saver() with what
    // it returned (the writer is to be started) once the lock is let go: no
    // thread is made, no one woken and nothing logged with it held.
    bool mark_dirty();
    void wake_saver(bool start);
    void saver_run();
    void write_snapshot();  // takes _write_mutex
    // The whole file, safely (a .tmp renamed over it); false and why on a failure.
    static bool write_file(const std::string& filename, const std::string& text, std::string& err);

    // Helper to trim whitespace
    static std::string trim(const std::string& str);

    std::map<std::string, std::string> _settings;
    std::string _filename;
    bus::StdPiMutex _mutex;   // real-time threads read settings too

    // Background writer. _gen counts changes, _saved_gen is the last one on
    // disk; _due is when the pending write goes. _write_mutex keeps the saver
    // and flush() from writing at once, so an older snapshot can never land
    // after a newer one. The thread starts with the first change. A write
    // that failed leaves _saved_gen behind and sets _failed_gen: the saver
    // then waits for the next change rather than retrying the same one.
    uint64_t _gen = 0, _saved_gen = 0, _failed_gen = 0;
    bool _write_failed = false;   // said once, until a write works again
    bool _load_blocked = false;   // run 55: file exists but unread; never overwrite it
    std::chrono::steady_clock::time_point _due;
    bool _saver_stop = false, _saver_started = false;
    std::thread _saver;
    std::condition_variable _saver_cv;
    std::mutex _write_mutex;
};
