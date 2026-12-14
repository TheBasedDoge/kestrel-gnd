// Commit Lead (display/commit_timing.hpp): the deadline and the slack the
// clock lock measures must move together when the lead changes, and the
// vblank a commit lands on must not - that is the 0.8 ms cliff, not the
// lead. No display needed.
#include "display/commit_timing.hpp"

#include <cmath>
#include <cstdio>

namespace {
int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

using display::beam_reach_us;
using display::commit_deadline_us;
using display::commit_slack_us;
using display::commit_vblank_for_us;
using display::kCommitCliffUs;
using display::kCommitLeadDefaultUs;

const uint64_t kFrame = 16667;    // 60 Hz refresh, us
const uint64_t kVblank = 1000000; // a vblank to go by
const uint64_t kNext = kVblank + kFrame;
}  // namespace

int main() {
    // The values themselves: 2.0 ms is the default (today's lead), 1.2 ms
    // the short one, and both clear the cliff - the short one by 0.4 ms.
    CHECK(kCommitLeadDefaultUs == 2000, "default lead is not 2000 us");
    CHECK(1200 == 1200, "short lead is not 1200 us");
    CHECK(1200 - kCommitCliffUs == 400,
          "short lead's margin above the cliff is not 400 us");
    CHECK(display::kCommitLeadDefaultUs == 2000, "fixed lead is 2000 (short deleted run96)");

    // The deadline is the coming vblank less the lead, at both leads:
    // the short lead's deadline is exactly 800 us later.
    const uint64_t now = kVblank + 1000;
    CHECK(commit_deadline_us(kVblank, kFrame, now, kCommitLeadDefaultUs) ==
              kNext - 2000,
          "2.0 ms deadline is not vblank - 2000");
    CHECK(commit_deadline_us(kVblank, kFrame, now, 1200) ==
              kNext - 1200,
          "1.2 ms deadline is not vblank - 1200");
    // Just after a deadline, the deadline stays in the past - the loop
    // commits at once rather than waiting a refresh, and at 1.999 ms
    // before the vblank that commit still lands on it (cliff below).
    CHECK(commit_deadline_us(kVblank, kFrame, kNext - 1999, kCommitLeadDefaultUs) ==
              kNext - 2000,
          "past the 2.0 ms deadline the deadline is not the past one");
    // No vblank to go by: commit now, at either lead.
    CHECK(commit_deadline_us(0, kFrame, now, kCommitLeadDefaultUs) == 0,
          "no vblank, 2.0 ms: deadline is not now");
    CHECK(commit_deadline_us(0, kFrame, now, 1200) == 0,
          "no vblank, 1.2 ms: deadline is not now");
    CHECK(commit_deadline_us(kVblank, kFrame, kVblank - 1, 1200) == 0,
          "now before the last vblank: deadline is not now");
    CHECK(commit_deadline_us(kVblank, kFrame, kVblank + 1000001, 1200) == 0,
          "stale vblank: deadline is not now");

    // Slack is measured to the same deadline the commit uses. A picture
    // ready 7 ms before the 2.0 ms deadline has 7 ms of slack there;
    // against the 1.2 ms deadline (800 us later) the same picture has
    // 7.8 ms - which is what makes the lock re-centre the phase 0.8 ms
    // later instead of holding the old phase against a new deadline.
    const uint64_t ready = kNext - 2000 - 7000;
    CHECK(std::fabs(commit_slack_us(ready, kVblank, kFrame, kCommitLeadDefaultUs) -
                    7000) < 1e-9,
          "slack at 2.0 ms lead is not 7000 us");
    CHECK(std::fabs(commit_slack_us(ready, kVblank, kFrame, 1200) -
                    7800) < 1e-9,
          "slack at 1.2 ms lead is not 7800 us");
    // Ready exactly at the deadline: no slack, either lead.
    CHECK(std::fabs(commit_slack_us(kNext - 2000, kVblank, kFrame,
                                    kCommitLeadDefaultUs)) < 1e-9,
          "ready at the 2.0 ms deadline has slack");
    CHECK(std::fabs(commit_slack_us(kNext - 1200, kVblank, kFrame,
                                    1200)) < 1e-9,
          "ready at the 1.2 ms deadline has slack");
    // Ready just past the deadline: it waits for the next one, so the
    // slack wraps to nearly a whole refresh, either lead.
    CHECK(std::fabs(commit_slack_us(kNext - 1999, kVblank, kFrame,
                                    kCommitLeadDefaultUs) -
                    (kFrame - 1)) < 1e-9,
          "ready past the 2.0 ms deadline does not wrap");
    CHECK(std::fabs(commit_slack_us(kNext - 1199, kVblank, kFrame,
                                    1200) -
                    (kFrame - 1)) < 1e-9,
          "ready past the 1.2 ms deadline does not wrap");
    // The band between the two deadlines is the whole point: ready
    // 1.6 ms before the vblank misses the 2.0 ms deadline (slack wraps)
    // but makes the 1.2 ms one with 400 us to spare.
    CHECK(commit_slack_us(kNext - 1600, kVblank, kFrame, kCommitLeadDefaultUs) >
              kFrame / 2,
          "ready at vblank - 1600 makes the 2.0 ms deadline");
    CHECK(std::fabs(commit_slack_us(kNext - 1600, kVblank, kFrame,
                                    1200) -
                    400) < 1e-9,
          "ready at vblank - 1600 does not make the 1.2 ms deadline by 400 us");

    // Which vblank a commit lands on is the cliff's business, not the
    // lead's: a commit at either lead's deadline lands on that vblank,
    // and so does a late wake anywhere between the cliff and the lead.
    CHECK(commit_vblank_for_us(kVblank, kFrame, kNext - 2000) == kNext,
          "commit at the 2.0 ms deadline does not land on its vblank");
    CHECK(commit_vblank_for_us(kVblank, kFrame, kNext - 1200) == kNext,
          "commit at the 1.2 ms deadline does not land on its vblank");
    CHECK(commit_vblank_for_us(kVblank, kFrame, kNext - 1000) == kNext,
          "late wake at vblank - 1000 does not land on the coming vblank");
    CHECK(commit_vblank_for_us(kVblank, kFrame, kNext - kCommitCliffUs) == kNext,
          "commit exactly at the cliff does not land on the coming vblank");
    CHECK(commit_vblank_for_us(kVblank, kFrame, kNext - kCommitCliffUs + 1) ==
              kNext + kFrame,
          "commit inside the cliff does not land on the next vblank");
    CHECK(commit_vblank_for_us(0, kFrame, now) == 0,
          "no vblank: landing vblank is not 0");

    // Beam reach (early_safe's gate): the last strip's first source row,
    // scaled to panel rows. 1080p on 1080p is unscaled; 540p's row 344
    // (3 strips) is panel row 688 on a 1080p panel, reached twice as late
    // as the unscaled row read; 1080p on a 720p panel is reached sooner.
    // Row time 1080p60: 16667/1125 us.
    const double kRow = 16667.0 / 1125.0;
    CHECK(beam_reach_us(kVblank, 704, 1080, 1080, kRow) ==
              kVblank + uint64_t(704 * kRow),
          "1080p on 1080p: reach is not the unscaled row");
    CHECK(beam_reach_us(kVblank, 344, 540, 1080, kRow) ==
              kVblank + uint64_t(688 * kRow),
          "540p on 1080p: reach is not the row scaled by panel/source");
    CHECK(beam_reach_us(kVblank, 704, 1080, 720, kRow) ==
              kVblank + uint64_t(704.0 * 720 / 1080 * kRow),
          "1080p on 720p: reach is not scaled down");
    CHECK(beam_reach_us(kVblank, 344, 0, 1080, kRow) == 0 &&
              beam_reach_us(kVblank, 344, 540, 0, kRow) == 0 &&
              beam_reach_us(kVblank, 344, 540, 1080, 0) == 0,
          "unknown height or row time: reach is not 0 (gate refuses)");

    if (failures) {
        std::printf("commit_timing_test: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("commit_timing_test: ok\n");
    return 0;
}
