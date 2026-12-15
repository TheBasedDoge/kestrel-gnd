#pragma once
// Run101 (Alex 2026-12-14): settings are assumed constant
// until an actual update changes them. Capability landing /
// link return config-resets ONLY if the commanded value
// differs from the last landed value; same value landing
// after a link drop clears nothing. Compared values are
// commanded (early frac dial, codec air MHz); air "actual"
// is a commanded echo, stated plainly, not measured.
// Air restart (battery swap / kestrel-air restart, run=
// token change) invalidates trackers: air reverted to
// default, resend steps geometry, non-default landing
// resets once. Same run= across a drop = same air process,
// settings retained, no reset.
namespace display {
struct LandingTracker {
    int default_value;
    int last_landed = 0;
    bool known = false;
    bool was_held = true;
    void invalidate() { known = false; was_held = true; }
    // Returns true exactly when a config reset is owed.
    bool observe(bool held, int value) {
        if (held) { was_held = true; return false; }
        if (!was_held) {  // steady landed: menu path already
            last_landed = value; known = true;  // reset on change
            return false;
        }
        was_held = false;
        if (!known) {  // first landing after boot
            known = true; last_landed = value;
            return value != default_value;
        }
        if (value != last_landed) { last_landed = value; return true; }
        return false;  // same value: assumed constant, no reset
    }
};
}  // namespace display
