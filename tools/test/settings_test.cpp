// Host test of the settings file (base/settings.hpp): the typed settings read
// their defaults until set, a value goes to the file in the text it always
// had ("true", "42", "1.500000"), comes back from it, and a value the file
// holds in some other form reads as the default. The file is replaced whole
// (a .tmp renamed over it, a link followed to its target), and a write that
// fails is tried again by the next save.
#include <cstdio>
#include <fcntl.h>
#include <thread>
#include <atomic>
#include <fstream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include "base/settings.hpp"
#include "radio/link_fallback_setting.hpp"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static const Setting<int> kInt{"an_int", 7};
static const Setting<bool> kBool{"a_bool", true};
static const Setting<float> kFloat{"a_float", 0.25f};
static const Setting<std::string> kText{"a_text", "dflt"};

static std::string slurp(const std::string& path) {
    std::ifstream f(path);
    return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

int main() {
    char path[] = "/tmp/settings_test_XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0) { std::printf("FAIL: no temp file\n"); return 1; }
    close(fd);

    {
        Settings s;
        s.load(path);   // empty: every setting reads its default
        CHECK(s.get(kInt) == 7 && s.get(kBool) && s.get(kFloat) == 0.25f && s.get(kText) == "dflt");
        CHECK(s.text(kInt).empty());
        s.set(kInt, 42);
        s.set(kBool, false);
        s.set(kFloat, 1.5f);
        s.set(kText, "hello");
        s.set_text(Setting<float>{"a_period", 0.0f}, "16666.667");
        CHECK(s.get(kInt) == 42 && !s.get(kBool) && s.get(kFloat) == 1.5f && s.get(kText) == "hello");
        s.flush();
    }
    const std::string file = slurp(path);
    CHECK(file.find("an_int: 42\n") != std::string::npos);
    CHECK(file.find("a_bool: false\n") != std::string::npos);
    CHECK(file.find("a_float: 1.500000\n") != std::string::npos);
    CHECK(file.find("a_text: hello\n") != std::string::npos);
    CHECK(file.find("a_period: 16666.667\n") != std::string::npos);

    {
        Settings s;
        s.load(path);
        CHECK(s.get(kInt) == 42 && !s.get(kBool) && s.get(kFloat) == 1.5f && s.get(kText) == "hello");
        CHECK(s.get(Setting<float>{"a_period", 0.0f}) > 16666.66f);
        s.remove(kText);
        CHECK(s.get(kText) == "dflt");
        // Another form than the setting's: its default (an old bool where a
        // number is read now, as hud_reactivity's migration expects).
        s.set_text(kInt, "true");
        CHECK(s.get(kInt) == 7 && s.text(kInt) == "true");
        s.set_text(kBool, "1");
        CHECK(s.get(kBool));
        s.set_text(kBool, "maybe");
        CHECK(s.get(kBool));   // the default
        s.flush();
    }
    CHECK(slurp(path).find("a_text") == std::string::npos);
    CHECK(access((std::string(path) + ".tmp").c_str(), F_OK) != 0);   // none left behind
    unlink(path);

    char dir[] = "/tmp/settings_test_dir_XXXXXX";
    if (!mkdtemp(dir)) { std::printf("FAIL: no temp dir\n"); return 1; }
    const std::string d = dir;

    // A link: its target is written, the link stays a link - also one whose
    // target is not made yet.
    {
        CHECK(symlink("real.yaml", (d + "/link.yaml").c_str()) == 0);
        Settings s;
        s.load(d + "/link.yaml");
        s.set(kInt, 5);
        s.flush();
        struct stat st;
        CHECK(lstat((d + "/link.yaml").c_str(), &st) == 0 && S_ISLNK(st.st_mode));
        CHECK(slurp(d + "/real.yaml").find("an_int: 5\n") != std::string::npos);
        s.set(kInt, 6);
        s.flush();
        CHECK(lstat((d + "/link.yaml").c_str(), &st) == 0 && S_ISLNK(st.st_mode));
        CHECK(slurp(d + "/real.yaml").find("an_int: 6\n") != std::string::npos);
        CHECK(access((d + "/real.yaml.tmp").c_str(), F_OK) != 0);
    }
    unlink((d + "/link.yaml").c_str());
    unlink((d + "/real.yaml").c_str());

    // A write that cannot be done (its folder is not there - so even as
    // root) stays unsaved, and the next flush writes it once it can.
    {
        const std::string sub = d + "/sub";
        Settings s;
        s.load(sub + "/k.yaml");
        s.set(kInt, 9);
        s.flush();
        CHECK(access((sub + "/k.yaml").c_str(), F_OK) != 0);
        CHECK(mkdir(sub.c_str(), 0755) == 0);
        s.flush();
        CHECK(slurp(sub + "/k.yaml").find("an_int: 9\n") != std::string::npos);
        CHECK(access((sub + "/k.yaml.tmp").c_str(), F_OK) != 0);
        unlink((sub + "/k.yaml").c_str());
        rmdir(sub.c_str());
    }
    // Run 45: the load report counts keys, malformed lines and
    // duplicates; a missing file reports not-opened, not zero keys
    // in an opened one; numbers parse whole or read as the default.
    {
        const std::string p = d + "/report.yaml";
        { std::ofstream f(p); f << "# comment\nan_int: 42\nno colon here\n"
                                << "an_int: 43\n: orphan\na_float: 2.5x\n"; }
        Settings s;
        const auto r = s.load(p);
        CHECK(r.opened && r.keys == 2 && r.malformed == 2 && r.duplicates == 1);
        CHECK(s.get(kInt) == 43);          // last duplicate wins
        CHECK(s.get(kFloat) == 0.25f);     // "2.5x" is not a float
        s.set_text(kInt, "500abc");
        CHECK(s.get(kInt) == 7);           // nor is "500abc" an int
        s.set_text(kInt, "-12");
        CHECK(s.get(kInt) == -12);
        unlink(p.c_str());
        Settings missing;
        const auto rm = missing.load(d + "/not-there.yaml");
        CHECK(!rm.opened && rm.keys == 0 && rm.malformed == 0);
    }
    // Run 55: an existing file that cannot be read (a directory
    // stands in for unreadable, root-proof) reports why, and a save
    // refuses to overwrite it with defaults.
    {
        Settings s;
        const auto r = s.load(d);
        CHECK(!r.opened && !r.error.empty());
        s.set(kInt, 1);
        s.flush();
        struct stat st;
        CHECK(stat(d.c_str(), &st) == 0 && S_ISDIR(st.st_mode));
        CHECK(access((d + ".tmp").c_str(), F_OK) != 0);
        const auto rm = Settings().load(d + "/not-there.yaml");
        CHECK(!rm.opened && rm.error.empty());   // missing is not an error
    }
    // Run108 rename migration: every legacy Link Fallback selection
    // survives under the new key, the legacy key is removed, and the
    // result is flushed. New key wins if both exist; invalid stored
    // values become OFF rather than a guessed AUTO/LOCK R0.
    {
        namespace rs = radio::setting;
        for (int value : {0, 1, 2}) {
            const std::string p = d + "/link-fallback-legacy-" + std::to_string(value) + ".yaml";
            { std::ofstream f(p); f << "ar8030_race_mode: " << value << "\n"; }
            Settings s;
            s.load(p);
            const auto migrated = radio::migrate_link_fallback_setting(s);
            CHECK(migrated.value == value && migrated.changed && migrated.flushed);
            CHECK(s.get(rs::ar8030_link_fallback_mode) == value);
            CHECK(!s.has_key(rs::ar8030_race_mode_legacy.key));
            const std::string file = slurp(p);
            CHECK(file.find("ar8030_link_fallback_mode: " + std::to_string(value) + "\n") !=
                  std::string::npos);
            CHECK(file.find("ar8030_race_mode:") == std::string::npos);
            Settings reloaded;
            reloaded.load(p);
            CHECK(reloaded.get(rs::ar8030_link_fallback_mode) == value);
            unlink(p.c_str());
        }
        {
            const std::string p = d + "/link-fallback-both.yaml";
            { std::ofstream f(p); f << "ar8030_race_mode: 2\nar8030_link_fallback_mode: 1\n"; }
            Settings s;
            s.load(p);
            const auto migrated = radio::migrate_link_fallback_setting(s);
            CHECK(migrated.value == 1 && migrated.changed && migrated.flushed);
            CHECK(s.get(rs::ar8030_link_fallback_mode) == 1);
            CHECK(!s.has_key(rs::ar8030_race_mode_legacy.key));
            unlink(p.c_str());
        }
        {
            // Invalid new key does not destroy a valid legacy selection.
            const std::string p = d + "/link-fallback-rescue.yaml";
            { std::ofstream f(p); f << "ar8030_race_mode: 2\nar8030_link_fallback_mode: 9\n"; }
            Settings s;
            s.load(p);
            const auto migrated = radio::migrate_link_fallback_setting(s);
            CHECK(migrated.value == 2 && migrated.invalid_new && migrated.flushed);
            CHECK(s.get(rs::ar8030_link_fallback_mode) == 2);
            CHECK(!s.has_key(rs::ar8030_race_mode_legacy.key));
            unlink(p.c_str());
        }
        for (const char* stored : {"ar8030_race_mode: 9\n", "ar8030_race_mode: AUTO\n",
                                   "ar8030_link_fallback_mode: 9\n"}) {
            const std::string p = d + "/link-fallback-invalid.yaml";
            { std::ofstream f(p); f << stored; }
            Settings s;
            s.load(p);
            const auto migrated = radio::migrate_link_fallback_setting(s);
            CHECK(migrated.value == 0 && migrated.changed && migrated.flushed);
            CHECK(migrated.invalid_legacy || migrated.invalid_new);
            CHECK(s.get(rs::ar8030_link_fallback_mode) == 0);
            CHECK(!s.has_key(rs::ar8030_race_mode_legacy.key));
            unlink(p.c_str());
        }
    }
    // The log stuck (its pipe full) while a failed save is being said: a
    // setting is still read and set at once, by a real-time thread too.
    {
        Settings s;
        s.load(d + "/no/such/directory/settings");
        int full[2];
        CHECK(pipe(full) == 0);
        fcntl(full[1], F_SETFL, O_NONBLOCK);
        char fill[4096] = {};
        while (write(full[1], fill, sizeof fill) > 0) {}
        while (write(full[1], fill, 1) > 0) {}
        fcntl(full[1], F_SETFL, 0);
        std::fflush(stderr);
        const int real = dup(2);
        dup2(full[1], 2);
        s.set(kInt, 1);
        usleep(600000);                                    // the writer: at 200 ms, and stuck
        std::atomic<bool> done{false};
        std::thread t([&] { s.set(kInt, 2); if (s.get(kInt) == 2) done = true; });
        usleep(300000);
        const bool at_once = done;
        dup2(real, 2);
        std::thread drain([&] { while (read(full[0], fill, sizeof fill) > 0) {} });
        t.join();
        s.flush();
        close(full[1]);
        drain.join();
        close(full[0]);
        close(real);
        CHECK(at_once);
    }
    rmdir(dir);
    if (fails) return 1;
    std::printf("settings_test: ok\n");
    return 0;
}
