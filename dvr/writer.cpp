#include "writer.hpp"
#include "dvr_library.hpp"
#include "base/time_util.h"
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>
namespace {
using dvr_lib::ends_with;
// A recording purge_oldest_recordings may delete.
bool purgeable(const std::string& name, const std::string& keep) {
    if (name.rfind("fpvOS_", 0) != 0 && name.rfind("kestrel_", 0) != 0 && name.rfind("recording_", 0) != 0) return false;
    return (ends_with(name, ".mp4") || ends_with(name, ".h265")) && name != keep;
}
uint64_t size_of(const std::string& path) {
    struct stat st;
    return stat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode) ? (uint64_t)st.st_size : 0;
}
// dir's purgeable recordings, oldest first: their mtime and path. Those made
// since this boot come last whatever their date: where the RTC is not read
// the clock starts in 2017, and by date alone the flights just recorded would
// be the first to go, before last month's.
std::vector<std::pair<time_t, std::string>> recordings_in(const std::string& dir, const std::string& keep) {
    std::vector<std::pair<time_t, std::string>> files;
    DIR* d = opendir(dir.c_str());
    if (!d) return files;
    const time_t now = time(nullptr);
    struct timespec up{};
    clock_gettime(CLOCK_BOOTTIME, &up);
    const time_t boot = now - up.tv_sec;
    const auto this_boot = [&](time_t t) { return t >= boot && t <= now + 60; };
    struct dirent* ent;
    while ((ent = readdir(d)) != nullptr) {
        const std::string name = ent->d_name;
        if (!purgeable(name, keep)) continue;
        const std::string path = dir + "/" + name;
        struct stat fst;
        if (stat(path.c_str(), &fst) != 0 || !S_ISREG(fst.st_mode)) continue;
        files.emplace_back(fst.st_mtime, path);
    }
    closedir(d);
    std::sort(files.begin(), files.end(), [&](const auto& a, const auto& b) {
        const bool na = this_boot(a.first), nb = this_boot(b.first);
        return na != nb ? nb : a < b;
    });
    return files;
}
// A recording's companions: its gallery thumbnail and its telemetry sidecar.
std::vector<std::string> companions(const std::string& dir, const std::string& path) {
    const std::string name = path.substr(path.find_last_of('/') + 1);
    return {dvr_lib::thumb_path(dir, name), dvr_lib::telemetry_path(path)};
}
}
// The free space kept on the card while recording: a minute of the recording
// at its rate so far, and at least what REC start makes (no rate known yet).
// Looked at every 32 MB written or every 5 s, whichever comes first.
constexpr uint64_t kMinFreeBytes    = kDvrMinFreeBytes;
constexpr uint64_t kHeadroomUs      = 60000000;
constexpr uint64_t kSpaceCheckBytes = 32ull << 20;
constexpr uint64_t kSpaceCheckUs    = 5000000;
// The muxer's writes are mostly small: a fragment per sample, each its moof
// (~100 B), mdat header (8 B) and data - ~130 fragments a second while
// recording with the overlay, meta and gyro tracks, ~390 writes. Queued one by
// one, each was a vector of its own, a wake of the writer and a pwrite. Writes
// that carry on where the last one ended now join it, and the writer wakes
// for a batch's worth, or every kWakeUs: ~15 pwrites a second at 25 Mbps.
// A chunk is made at its full size and never grows: under the 256 KB from
// which malloc maps a block of its own (app/ascent_main.cpp), so that they come
// from the heap and go back to it, not from a mapping made anew each time.
constexpr size_t   kChunkBytes = 192u << 10;
constexpr size_t   kWakeBytes  = kChunkBytes;  // the writer is woken from this much queued
constexpr auto     kWakeUs     = std::chrono::milliseconds(100);

DvrWriter::DvrWriter(int fd, std::string dir, std::string name, std::function<void(const char*)> on_fail, size_t max_queued)
	: fd_(fd), max_queued_(max_queued), dir_(std::move(dir)), name_(std::move(name)), on_fail_(std::move(on_fail)) {
	start_us_ = checked_us_ = get_time_us();
	t_ = std::thread([this] { run(); });
}

// A minute of the recording at its rate so far, kMinFreeBytes at least.
uint64_t DvrWriter::headroom() const {
	const uint64_t el = get_time_us() - start_us_;
	const uint64_t room = el >= 2000000 ? (uint64_t)((double)written_ * kHeadroomUs / el) : 0;
	return std::max(kMinFreeBytes, room);
}

DvrWriter::DvrWriter(int fd, size_t max_queued)
    : DvrWriter(fd, "", "", nullptr, max_queued) {}

DvrWriter::~DvrWriter() { finish(); }
bool DvrWriter::finish() {
	{
		std::lock_guard<std::mutex> lk(m_);
		done_ = true;
	}
	work_.notify_one();
	if (t_.joinable()) t_.join();
	return !failed_;
}

int DvrWriter::write(int64_t offset, const void* buf, size_t size) {
	if (failed_) return 1;   // the card stopped taking it: nothing more is queued
	const uint8_t* p = static_cast<const uint8_t*>(buf);
	{
		std::unique_lock<std::mutex> lk(m_);
		room_.wait(lk, [this] { return held_ < max_queued_ || failed_ || done_; });
		if (failed_ || done_) return 1;
		Chunk* last = q_.empty() ? nullptr : &q_.back();
		if (last && last->offset + (int64_t)last->data.size() == offset && last->data.size() + size <= last->data.capacity()) {
			last->data.insert(last->data.end(), p, p + size);
		} else {
			std::vector<uint8_t> data;
			// At the file's end more follows: a whole chunk. Back over what is
			// written already (the muxer's headers at the end): only itself.
			data.reserve(offset >= next_ ? std::max(size, kChunkBytes) : size);
			data.insert(data.end(), p, p + size);
			held_ += data.capacity();
			q_.push_back({offset, std::move(data)});
		}
		next_ = std::max(next_, offset + (int64_t)size);
		queued_ += size;
		// The writer looks every kWakeUs anyway; not left to that when the next
		// write would wait for room.
		if (queued_ < kWakeBytes && held_ < max_queued_) return failed_ ? 1 : 0;
	}
	work_.notify_one();
	return failed_ ? 1 : 0;
}

void DvrWriter::run() {
	pthread_setname_np(pthread_self(), "dvr-writer");
	uint64_t last_sync_us = get_time_us();
	for (;;) {
		std::deque<Chunk> batch;
		bool done;
		{
			std::unique_lock<std::mutex> lk(m_);
			work_.wait_for(lk, kWakeUs, [this] { return queued_ >= kWakeBytes || held_ >= max_queued_ || done_; });
			batch.swap(q_);
			queued_ = held_ = 0;
			done = done_;
		}
		room_.notify_all();
		for (const Chunk& c : batch) {
			size_t off = 0;
			int room_tries = 0;
			while (off < c.data.size() && !failed_) {
				ssize_t n = pwrite(fd_, c.data.data() + off, c.data.size() - off, (off_t)(c.offset + off));
				if (n > 0) {
					off += (size_t)n; written_ += (uint64_t)n;
					end_ = std::max(end_, (int64_t)(c.offset + off));
					continue;
				}
				const int err = n < 0 ? errno : 0;
				if (err == EINTR) continue;
				// The card full: the oldest finished recordings make way and the
				// write goes again - a few times, as one still open elsewhere (the
				// gallery playing it) frees nothing until it is closed.
				if (err == ENOSPC && !dir_.empty() && room_tries++ < 3 &&
				    purge_oldest_recordings(dir_, headroom(), name_) > 0)
					continue;
				// Said once: nothing is written after it, and the recording is
				// ended (on_fail) - it used to drop everything without a word,
				// REC still on the HUD.
				printf("DVR: write failed: %s - the recording ends here\n", err ? strerror(err) : "no progress");
				failed_ = true;
				room_.notify_all();
				if (on_fail_) on_fail_(err == ENOSPC ? "CARD FULL" : "CARD ERROR");
			}
		}
		// Room on the card, now and then, from the oldest finished recordings:
		// it was made at REC start only, and once the card was full every
		// recording stopped at the 300 MB made then.
		const uint64_t now = get_time_us();
		if (!dir_.empty() && !failed_ &&
		    (written_ - checked_at_ >= kSpaceCheckBytes || now - checked_us_ >= kSpaceCheckUs)) {
			checked_at_ = written_;
			checked_us_ = now;
			purge_oldest_recordings(dir_, headroom(), name_);
		}
		// Once a second, push what has been written onto the card: until then
		// it is only in the page cache, and on the exFAT DVR partition even the
		// file's length is not updated - a power cut would lose all of it. With
		// fragmented MP4 what it loses is what came since the last sync began:
		// a second, the kWakeUs a write may wait here and the time the sync
		// itself takes - 1.0 to 1.35 s on a good card, more on one that stalls.
		if (done || now - last_sync_us >= 1000000) {
			last_sync_us = now;
			if (fsync(fd_)) {
				if (!failed_.exchange(true)) {
					room_.notify_all();
					if (on_fail_) on_fail_("CARD ERROR");
				}
			} else if (end_ > dropped_to_) {
				// What is on the card now leaves the page cache: nothing reads it
				// back while recording, and left there it filled the memory of a
				// 137 MB receiver at ~2.5 MB/s until the kernel had to reclaim -
				// often in the thread asking for a page, the radio's included
				// (12-18 Nano: 1340 stalls, slices 90 ms late after REC start).
				static const int64_t page = std::max<int64_t>(1, sysconf(_SC_PAGESIZE));
				const int64_t to = end_ / page * page;
				if (to > dropped_to_) {
					const int err = posix_fadvise(fd_, (off_t)dropped_to_, (off_t)(to - dropped_to_), POSIX_FADV_DONTNEED);
					if (!err) dropped_to_ = to;
					else if (!drop_said_) {
						drop_said_ = true;
						printf("DVR: what is recorded stays in memory (posix_fadvise: %s)\n", strerror(err));
					}
				}
			}
		}
		if (done) {
			std::lock_guard<std::mutex> lk(m_);
			if (q_.empty()) return;
		}
	}
}

uint64_t purge_oldest_recordings(const std::string& dir, uint64_t min_free_bytes, const std::string& keep) {
    struct statvfs st;
    if (statvfs(dir.c_str(), &st) != 0) return 0;
    uint64_t avail = (uint64_t)st.f_bavail * (uint64_t)st.f_frsize;
    if (avail >= min_free_bytes) return 0;

    uint64_t total = 0;
    for (const auto& f : recordings_in(dir, keep)) {
        if (avail >= min_free_bytes) break;
        uint64_t freed = size_of(f.second);
        if (remove(f.second.c_str()) == 0) {
            printf("DVR: low on space, removed oldest recording %s\n", f.second.c_str());
            for (const auto& c : companions(dir, f.second)) {
                const uint64_t n = size_of(c);
                if (n && remove(c.c_str()) == 0) freed += n;
            }
            avail += freed;
            total += freed;
        } else {
            printf("DVR: low on space, failed to remove %s: %s\n", f.second.c_str(), strerror(errno));
        }
    }
    return total;
}

uint64_t reclaimable_recording_bytes(const std::string& dir, const std::string& keep) {
    uint64_t total = 0;
    for (const auto& f : recordings_in(dir, keep)) {
        total += size_of(f.second);
        for (const auto& c : companions(dir, f.second)) total += size_of(c);
    }
    return total;
}
