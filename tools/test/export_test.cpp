#include "dvr/export_job.hpp"
#include "dvr/dvr_library.hpp"
#include "dvr/export_source.hpp"
#include "dvr/strip_combine.hpp"
#include "recording_fixture.hpp"
#include <chrono>
#include <cstdio>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <algorithm>
#include <iterator>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
namespace fs = std::filesystem;
static void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
template <class F> static void wait(F condition) {
    for (int i = 0; i < 3000; ++i) {
        if (condition())
            return;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    throw std::runtime_error("export test timeout");
}
int main(int argc, char **argv) {
    // A child with the real worker's protocol; deliberately touch only OUTPUT.
    if (argc == 4) {
        FILE *f = fopen(argv[2], "wb");
        if (!f)
            return 1;
        const std::string mode = argv[3];
        fputs("test-only finalized video contents", f);
        fclose(f);
        puts("EXPORT PROGRESS 40");
        fflush(stdout);
        if (mode == "cancel")
            for (;;)
                pause();
        if (mode == "failure") {
            puts("EXPORT ERROR injected encoder error");
            return 1;
        }
        if (mode == "crash")
            return 2;
        puts("EXPORT DONE");
        return 0;
    }
    // The combine worker's invocation: kestrel-export --combine INPUT OUTPUT.part DECODER ENCODER.
    if (argc == 6 && std::string(argv[1]) == "--combine") {
        FILE *f = fopen(argv[3], "wb");
        if (!f)
            return 1;
        fputs("test-only finalized combined video contents", f);
        fclose(f);
        puts("EXPORT PROGRESS 40");
        fflush(stdout);
        puts("EXPORT DONE");
        return 0;
    }
    try {
        char temp[] = "export-test-XXXXXX";
        check(mkdtemp(temp), "test directory");
        struct Cleanup {
            std::string p;
            ~Cleanup() { fs::remove_all(p); }
        } cleanup{temp};
        const std::string directory = fs::absolute(temp), input = directory + "/clip.mp4";
        FILE *f = fopen(input.c_str(), "wb");
        check(f, "fixture file");
        auto *mux = MP4E_open(0, 0, f, [](int64_t off, const void *data, size_t size, void *c) -> int {
            FILE *file = static_cast<FILE *>(c);
            return fseeko(file, off, SEEK_SET) || fwrite(data, 1, size, file) != size;
        });
        mp4_h26x_writer_t writer{};
        check(mp4_h26x_write_init(&writer, mux, 64, 64, 1) == 0, "fixture track");
        for (const auto &p : recording_ps)
            check(mp4_h26x_write_nal(&writer, p.data(), p.size(), 1500) == 0, "fixture parameters");
        for (unsigned i = 0; i < recording_frames.size(); ++i) {
            const auto &p = recording_frames[i];
            check(mp4_h26x_write_nal(&writer, p.data(), p.size(), 1500 + i * 3) == 0, "fixture sample");
        }
        check(MP4E_close(mux) == 0, "fixture finalize");
        mp4_h26x_write_close(&writer);
        fclose(f);
        const auto original = fs::file_size(input);
        {
            dvr::ExportSource source(input);
            check(source.count == 8 && source.width == 64 && source.parameters.size() == 3,
                  "source metadata");
            uint64_t ticks = 0;
            for (unsigned i = 0; i < 8; ++i) {
                auto s = source.sample(i);
                check(s.bytes == recording_frames[i], "Annex B access unit preserved");
                check(s.ticks == 1500 + i * 3 && s.us == ticks * 1000000 / 90000,
                      "variable frame timing preserved");
                ticks += s.ticks;
            }
            check(source.duration_us == ticks * 1000000 / 90000, "duration preserved");
        }
        // Two strip tracks in one file: track 0 is the top strip (8 pictures),
        // track 1 the next (7: one dropped). The frame bytes are placeholders
        // - the reader never decodes - so the captures are defined by the
        // timeline and the start stamps, which is what the plan reads. Track 1
        // starts one capture in (its first picture was dropped in flight), and
        // its 3000-tick gap is the dropped capture after its fourth sample.
        const std::string strips = directory + "/strips.mp4";
        {
            FILE *sf = fopen(strips.c_str(), "wb");
            check(sf, "strip fixture file");
            auto *mux = MP4E_open(0, 0, sf, [](int64_t off, const void *data, size_t size, void *c) -> int {
                FILE *file = static_cast<FILE *>(c);
                return fseeko(file, off, SEEK_SET) || fwrite(data, 1, size, file) != size;
            });
            mp4_h26x_writer_t w0{}, w1{};
            check(mp4_h26x_write_init(&w0, mux, 64, 64, 1) == 0, "strip fixture track 0");
            check(mp4_h26x_write_init(&w1, mux, 64, 32, 1) == 0, "strip fixture track 1");
            for (const auto &p : recording_ps) {
                check(mp4_h26x_write_nal(&w0, p.data(), p.size(), 1500) == 0, "strip fixture track 0 parameters");
                check(mp4_h26x_write_nal(&w1, p.data(), p.size(), 1500) == 0, "strip fixture track 1 parameters");
            }
            for (unsigned i = 0; i < recording_frames.size(); ++i)
                check(mp4_h26x_write_nal(&w0, recording_frames[i].data(), recording_frames[i].size(), 1500) == 0,
                      "strip fixture track 0 sample");
            const unsigned durations1[7] = {1500, 1500, 1500, 3000, 1500, 1500, 1500};
            const unsigned frames1[7] = {0, 1, 2, 3, 5, 6, 7};
            for (unsigned i = 0; i < 7; ++i)
                check(mp4_h26x_write_nal(&w1, recording_frames[frames1[i]].data(), recording_frames[frames1[i]].size(),
                                         durations1[i]) == 0,
                      "strip fixture track 1 sample");
            MP4E_set_text_comment(mux, "kestrel strip tracks: one HEVC track per strip, top to bottom; "
                                       "track_order=0,1; start_us=1000000,1016667; coded=64,32");
            check(MP4E_close(mux) == 0, "strip fixture finalize");
            mp4_h26x_write_close(&w0);
            mp4_h26x_write_close(&w1);
            fclose(sf);
        }
        {
            dvr::ExportSource multi(strips, dvr::ExportSource::Mode::Multi);
            check(multi.track_count() == 2, "multi-track count");
            check(multi.track(0).width == 64 && multi.track(0).height == 64 && multi.track(0).count == 8,
                  "multi-track track 0");
            check(multi.track(1).width == 64 && multi.track(1).height == 32 && multi.track(1).count == 7,
                  "multi-track track 1");
            check(multi.track(1).parameters.size() == 3, "multi-track track 1 parameters");
            const auto t1 = multi.timestamps_us(1);
            check(t1.size() == 7 && t1[0] == 0 && t1[1] == 16666 && t1[2] == 33333 && t1[3] == 50000 &&
                      t1[4] == 83333 && t1[5] == 100000 && t1[6] == 116666,
                  "multi-track dropped picture is a 2x gap, not a renumbered index");
            auto s = multi.track_sample(1, 4);
            check(s.us == 83333 && s.ticks == 1500, "multi-track sample time and duration");
            check(multi.width == 64 && multi.height == 64 && multi.count == 8,
                  "multi-track public fields describe track 0");
            bool rejected = false;
            try {
                dvr::ExportSource bad(strips);
            } catch (...) {
                rejected = true;
            }
            check(rejected, "single-track source rejects a strip-tracks file");
            rejected = false;
            try {
                dvr::ExportSource bad(input, dvr::ExportSource::Mode::Multi);
            } catch (...) {
                rejected = true;
            }
            check(rejected, "multi-track source rejects a whole-picture file");
        }
        check(dvr_lib::is_strip_tracks(strips) && !dvr_lib::is_strip_tracks(input),
              "strip-tracks detection reads the file comment");
        {
            dvr_lib::StripTrackInfo info;
            check(dvr_lib::strip_track_info(strips, info), "strip track layout parsed");
            check(info.track_order.size() == 2 && info.track_order[0] == 0 && info.track_order[1] == 1,
                  "strip track order parsed");
            check(info.start_us.size() == 2 && info.start_us[0] == 1000000 && info.start_us[1] == 1016667,
                  "strip track start stamps parsed");
            check(info.coded.size() == 2 && info.coded[0] == 64 && info.coded[1] == 32,
                  "strip track coded heights parsed");
            dvr_lib::StripTrackInfo none;
            check(!dvr_lib::strip_track_info(input, none), "whole-picture file has no strip layout");
        }
        {
            // The pairing plan, from the absolute capture times: track 1
            // starts a capture in, drops the capture after its fourth sample,
            // and runs one capture past track 0. Nine pictures: the first
            // holds no second strip (the combiner skips it), the fifth holds
            // no second strip (a dropped picture), the last holds the first.
            dvr::ExportSource multi(strips, dvr::ExportSource::Mode::Multi);
            dvr_lib::StripTrackInfo info;
            check(dvr_lib::strip_track_info(strips, info), "strip layout for plan");
            std::vector<std::vector<uint64_t>> stamps(2);
            for (unsigned k = 0; k < 2; ++k) {
                auto rel = multi.timestamps_us(k);
                for (uint64_t t : rel) stamps[k].push_back(info.start_us[k] + t);
            }
            const auto plan = dvr::combine_plan(stamps);
            check(plan.size() == 9, "plan has a picture for every capture any strip has");
            const int want[9][2] = {{0, -1}, {1, 0}, {2, 1}, {3, 2}, {4, 3}, {5, -1}, {6, 4}, {7, 5}, {-1, 6}};
            for (size_t i = 0; i < plan.size(); ++i) {
                check(plan[i].n == 2 && plan[i].sample[0] == want[i][0] &&
                          plan[i].sample[1] == want[i][1],
                      "plan pairs strips by capture time, holding a missing strip");
                check(plan[i].ticks == 1500, "plan durations stay on the nominal grid");
            }
            check(plan[0].us == 1000000 && plan[8].us == 1133333, "plan pictures are in time order");
        }
        {
            // The plan on its own: aligned tracks pair by index, a strip 2 ms
            // adrift still pairs (within the 6 ms window), and two captures
            // 16.7 ms apart never merge into one picture.
            const auto aligned = dvr::combine_plan({{0, 16666, 33333}, {0, 16666, 33333}});
            check(aligned.size() == 3 && aligned[1].sample[0] == 1 && aligned[1].sample[1] == 1,
                  "aligned plan pairs by index");
            const auto drifted = dvr::combine_plan({{0, 16666, 33333}, {2000, 18666, 35333}});
            check(drifted.size() == 3 && drifted[1].sample[0] == 1 && drifted[1].sample[1] == 1,
                  "drifted plan still pairs one capture's strips");
            const auto empty = dvr::combine_plan({});
            check(empty.empty(), "empty plan");
            const auto single = dvr::combine_plan({{5000000}});
            check(single.size() == 1 && single[0].ticks == 1500, "single-picture plan lasts a frame");
            // Streaming planner: 4 tracks x 200k pictures, O(tracks) state.
            // Memory cap proof is structural: planner holds counts/idx/
            // pending only; count emitted without materialising a plan.
            {
                unsigned counts[4] = {200000, 199999, 200000, 199998};
                dvr::CombinePlanner pl(4, counts, [](unsigned k, unsigned i) {
                    return uint64_t(i) * 16666 + k * 1000;
                });
                dvr::CombinePicture pic; size_t emitted = 0; uint64_t last = 0;
                while (pl.next(pic)) { ++emitted; last = pic.us; check(pic.ticks > 0, "stream ticks"); }
                check(emitted == 200000 && last > 3000000000ull, "streaming planner large");
                check(sizeof(dvr::CombinePlanner) < 256, "planner state bounded");
            }
        }
        {
            // Overlap inference from coded heights: sum(coded) is the
            // picture height plus 2*ov per join. The MILD profile
            // (FRONT1 geometry, overlap 8) is the case that failed on
            // device when combine assumed ov=16 (1128 joined to 1032).
            unsigned h = 0;
            check(dvr::combine_overlap({336, 288, 288, 264}, 1920, &h) == 16 && h == 1080,
                  "CURRENT geometry overlap 16");
            check(dvr::combine_overlap({272, 288, 288, 328}, 1920, &h) == 16 && h == 1080,
                  "FRONT1 geometry overlap 16");
            check(dvr::combine_overlap({264, 272, 272, 320}, 1920, &h) == 8 && h == 1080,
                  "MILD profile overlap 8");
            check(dvr::combine_overlap({200, 272, 336, 320}, 1920, &h) == 8 && h == 1080,
                  "STRONG profile overlap 8");
            check(dvr::combine_overlap({328, 272, 272, 256}, 1920, &h) == 8 && h == 1080,
                  "CURRENT geometry overlap 8");
            check(dvr::combine_overlap({216, 184, 184, 184}, 1280, &h) == 8 && h == 720,
                  "720p overlap 8");
            check(dvr::combine_overlap({264, 272, 272, 322}, 1920, &h) == -1,
                  "coded heights that make no picture refused");
            check(dvr::combine_overlap({336, 288, 288, 264}, 1280, &h) == -1,
                  "coded heights at the wrong width refused");
            check(dvr::combine_overlap({1080}, 1920, &h) == -1, "one strip refused");
        }
        {
            std::ifstream in(input, std::ios::binary);
            std::vector<char> bytes{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
            const std::string tag="stts";
            auto at=std::search(bytes.begin(),bytes.end(),tag.begin(),tag.end());
            check(at!=bytes.end() && bytes.end()-at>=16,"fixture timing box");
            // Remove one timestamp while leaving eight indexed picture samples.
            std::fill(at+12,at+16,0);
            const auto path=directory+"/short-timing.mp4";
            {std::ofstream out(path,std::ios::binary);out.write(bytes.data(),bytes.size());}
            bool rejected=false;
            try{dvr::ExportSource bad(path);}catch(const std::exception&){rejected=true;}
            check(rejected,"short MP4 timestamp table rejected before indexing");
        }
        fs::create_symlink(input, directory + "/symlink.mp4");
        bool rejected = false;
        try {
            dvr::ExportSource bad(directory + "/symlink.mp4");
        } catch (...) {
            rejected = true;
        }
        check(rejected, "symlink source rejected");
        {
            std::ofstream bad(directory + "/bad.mp4", std::ios::binary);
            const char bytes[] = {0, 0, 0, 16, 'c', 't', 't', 's', 0, 0, 0, 0, 0, 0, 0, 0};
            bad.write(bytes, 16);
        }
        rejected = false;
        try {
            dvr::ExportSource bad(directory + "/bad.mp4");
        } catch (...) {
            rejected = true;
        }
        check(rejected, "composition offsets rejected");
        std::atomic<bool> suspended = false;
        std::atomic<unsigned> held = 0, resumed = 0;
        dvr::ExportJob job(directory, fs::read_symlink("/proc/self/exe"),
                           {[&](bool on) {
                                suspended = on;
                                if (on)
                                    ++held;
                                else
                                    ++resumed;
                            },
                            [&] { return suspended.load(); }});
        rejected = false;
        try {
            job.start("../clip.mp4", {"success"});
        } catch (...) {
            rejected = true;
        }
        check(rejected, "unsafe name rejected");
        job.start("clip.mp4", {"success"});
        wait([&] { return !job.state().busy; });
        auto first = job.state();
        check(!first.output.empty() && fs::exists(first.output) && first.percent == 100,
              "successful result published");
        check(!suspended && held == 1 && resumed == 1, "media restored after success");
        job.start("clip.mp4", {"success"});
        wait([&] { return !job.state().busy; });
        check(job.state().output != first.output && fs::exists(first.output),
              "repeat export does not overwrite");
        for (const std::string mode : {"cancel", "failure", "crash"}) {
            job.start("clip.mp4", {mode});
            if (mode == "cancel") {
                wait([&] { return job.state().percent == 40; });
                job.cancel();
            }
            wait([&] { return !job.state().busy; });
            check(job.state().output.empty() && !suspended,
                  "failed export restores media without publishing");
        }
        for (const auto &entry : fs::directory_iterator(directory + "/exports"))
            check(entry.path().filename().string()[0] != '.', "partial output cleaned");
        check(fs::file_size(input) == original && held == resumed,
              "original preserved and all resource leases released");
        {
            // The combine job: the worker is invoked with --combine, and the
            // result is published with the -combined- suffix, not -hud-.
            dvr::ExportJob combine_job(directory, fs::read_symlink("/proc/self/exe"),
                                       {[&](bool on) { suspended = on; }, [&] { return suspended.load(); }});
            combine_job.start_combine("strips.mp4", {"decoder", "encoder"});
            wait([&] { return !combine_job.state().busy; });
            const auto combined = combine_job.state();
            check(!combined.output.empty() && fs::exists(combined.output) && combined.percent == 100,
                  "combine result published");
            check(combined.output.find("-combined-") != std::string::npos &&
                      combined.message.rfind("Combined video saved: ", 0) == 0,
                  "combine result is named and reported as a combine");
            check(!suspended, "media restored after combine");
        }
        {
            // What a worker that outlived a crashed kestrel-gnd leaves behind.
            std::ofstream(directory + "/exports/.hud-Stale1") << "partial";
            std::ofstream(directory + "/exports/.hud-notours") << "kept";
            dvr::ExportJob restarted(directory, fs::read_symlink("/proc/self/exe"),
                                     {[](bool) {}, [] { return true; }});
            check(!fs::exists(directory + "/exports/.hud-Stale1") && fs::exists(directory + "/exports/.hud-notours"),
                  "stale partial removed at start, other files kept");
            fs::remove(directory + "/exports/.hud-notours");
        }
        {
            dvr::ExportJob shutdown(directory, fs::read_symlink("/proc/self/exe"),
                                    {[&](bool on) { suspended = on; }, [&] { return suspended.load(); }});
            shutdown.start("clip.mp4", {"cancel"});
            wait([&] { return shutdown.state().percent == 40; });
        }
        check(!suspended, "destructor cancels and joins worker before returning media");
        puts("PASS export timing, bounds, process lifecycle, cancellation, publication and original "
             "preservation");
        return 0;
    } catch (const std::exception &e) {
        fprintf(stderr, "FAIL %s\n", e.what());
        return 1;
    }
}
