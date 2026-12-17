#include "base/frame_log.hpp"
#include <cerrno>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <string>
#include <pthread.h>
#include <thread>
#include <unistd.h>

namespace frame_log {
namespace {
// Companion cap (run111 C19): matches the SD log's 64 MiB roll so the
// family bound is one number. Bench-tunable, not measured: if frames
// outrun the SD log the segment rolls on its own; sd_log's prune
// deletes every segment with its log.
constexpr size_t kRollBytes = 64u << 20;

struct State {
    std::mutex m;
    std::condition_variable cv;
    std::string path, header, pending;
    size_t dropped = 0;
    bool started = false;
};
State& st = *new State();   // never deleted, on purpose (threads outlive main's statics)

// Directory fsync once per file creation (run111 C21): the entry, not
// the data - coalesced to create/roll, never per chunk. On exFAT a
// flush may still cost whole-device writeback (C21); once per file is
// the cheap end of that. Failure is loud once per file via `warned`.
void sync_dir_of(const std::string& path, bool& warned) {
    const size_t slash = path.find_last_of('/');
    const std::string dir = slash == std::string::npos ? "."
                            : slash == 0 ? "/" : path.substr(0, slash);
    const int dfd = open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dfd < 0) return;
    if (fsync(dfd) != 0 && !warned) {
        warned = true;
        printf("frame-log: WARNING directory sync failed (%s) - per-frame "
               "log name may not survive a power cut\n", strerror(errno));
        fflush(stdout);
    }
    close(dfd);
}

void run() {
    // Started by whichever thread logs first (the radio's stats thread):
    // not real-time, whatever that one is.
    struct sched_param sp = {};
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    std::string open_path;      // base path append() last named
    unsigned segment = 0;       // roll segment within open_path
    int fd = -1;
    size_t file_bytes = 0;      // this segment's size, for the cap
    bool warned = false;
    size_t lost_carry = 0;      // dropped here, noted next pass (C20)
    for (;;) {
        std::string path, header, chunk;
        size_t lost;
        {
            std::unique_lock<std::mutex> lk(st.m);
            st.cv.wait_for(lk, std::chrono::seconds(2));
            path = st.path; header = st.header; chunk.swap(st.pending);
            lost = st.dropped + lost_carry;
            st.dropped = 0; lost_carry = 0;
        }
        if (path != open_path) {
            if (fd >= 0) {
                // Close-out sync checked (run111 C20): was unchecked,
                // so the tail of every companion could vanish silent.
                if (fsync(fd) != 0 && !warned)
                    printf("frame-log: WARNING card fsync failed (%s) on "
                           "close - per-frame log tail may be lost, check "
                           "card space/mount\n", strerror(errno)), fflush(stdout);
                close(fd); fd = -1;
            }
            open_path = path;
            segment = 0;
            warned = false;
        }
        if (fd < 0 && !open_path.empty()) {
            const std::string seg = segment_path(open_path, segment);
            fd = open(seg.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
            if (fd >= 0) {
                const off_t end = lseek(fd, 0, SEEK_END);
                file_bytes = end > 0 ? (size_t)end : 0;
                if (end == 0) {
                    chunk = header + chunk;
                    sync_dir_of(seg, warned);   // new entry, once (C21)
                }
            } else if (!warned) {
                warned = true;
                printf("frame-log: WARNING cannot open %s (%s) - per-frame "
                       "log not writing, check card space/mount\n",
                       seg.c_str(), strerror(errno));
                fflush(stdout);
            }
        }
        if (fd < 0) {
            // Nowhere to write: the chunk and its note are dropped,
            // counted for the next file's note, not silently eaten.
            lost_carry += lost + chunk.size();
            continue;
        }
        // The dropped-bytes note first; a partial/failed note leaves
        // the count un-noted for next pass (never double, never lost).
        size_t note_wrote = 0;
        bool note_ok = lost == 0;
        if (lost) {
            char note[64];
            const int k = snprintf(note, sizeof note,
                                   "# %zu bytes lost, the card was behind\n", lost);
            if (k > 0) {
                while (note_wrote < (size_t)k) {
                    const ssize_t r = write(fd, note + note_wrote, (size_t)k - note_wrote);
                    if (r <= 0) {
                        if (r < 0 && errno == EINTR) continue;
                        break;
                    }
                    note_wrote += (size_t)r;
                }
                note_ok = note_wrote == (size_t)k;
            }
        }
        size_t wrote = 0;
        bool write_ok = true;
        for (size_t w = 0; w < chunk.size();) {
            const ssize_t r = write(fd, chunk.data() + w, chunk.size() - w);
            if (r <= 0) {
                if (r < 0 && errno == EINTR) continue;
                write_ok = false;
                if (!warned) {
                    // Run 57: a full/failed card was silent here (the
                    // SD log has warned since run 49). Once per file.
                    warned = true;
                    printf("frame-log: WARNING card write failed (%s) - "
                           "per-frame log truncated, check card space/mount\n",
                           r < 0 ? strerror(errno) : "short write");
                    fflush(stdout);
                }
                break;
            }
            w += (size_t)r;
            wrote = w;
        }
        bool fsync_ok = true;
        if (should_sync(wrote + note_wrote, lost)) {
            // Checked (run111 C20): an fsync failure used to be
            // accounted landed. Now the chunk counts dropped (noted
            // next pass) and the file reopens, so a pulled/full card
            // stops claiming this segment.
            if (fsync(fd) != 0) {
                fsync_ok = false;
                if (!warned) {
                    warned = true;
                    printf("frame-log: WARNING card fsync failed (%s) - "
                           "per-frame chunk counted dropped, reopening, "
                           "check card space/mount\n", strerror(errno));
                    fflush(stdout);
                }
            }
        }
        const Accounting acc = account_chunk(wrote, chunk.size(), fsync_ok);
        lost_carry += acc.dropped;
        if (!note_ok || !fsync_ok) lost_carry += lost;   // re-note whole
        file_bytes += note_wrote + wrote;
        if (!write_ok || !fsync_ok) {
            close(fd); fd = -1;   // reopen (append) next pass
            continue;
        }
        if (should_roll(file_bytes, kRollBytes)) {
            // Bounded companion (C19): next segment, fresh header.
            // The roll itself is a transition, said once per segment.
            if (fsync(fd) != 0 && !warned)
                printf("frame-log: WARNING card fsync failed (%s) at roll "
                       "- per-frame segment tail may be lost\n",
                       strerror(errno)), fflush(stdout);
            close(fd); fd = -1;
            segment++;
            warned = false;
            if (const int old = segment_to_prune(segment, 30); old >= 0)
                unlink(segment_path(open_path, (unsigned)old).c_str());
            printf("frame-log: rolled to %s at %zu bytes (cap %zu)\n",
                   segment_path(open_path, segment).c_str(), file_bytes,
                   kRollBytes);
            fflush(stdout);
            // The new segment is created on the next pass, with its
            // header (the lseek==0 path above) - not empty, not now.
        }
    }
}
}  // namespace

void append(const std::string& path, const std::string& header, std::string lines) {
    std::lock_guard<std::mutex> lk(st.m);
    if (!st.started) { st.started = true; std::thread(run).detach(); }
    if (path != st.path) { st.path = path; st.header = header; }
    if (st.pending.size() + lines.size() > (1u << 20)) { st.dropped += lines.size(); return; }
    st.pending += lines;
}
}  // namespace frame_log
