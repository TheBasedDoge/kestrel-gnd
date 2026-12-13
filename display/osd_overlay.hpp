#pragma once
// OSD Overlay (DISPLAY > ADVANCED, run 69, round13/gates3.md
// idea 7): the price cell for the full-screen ARGB overlay
// plane the VO blends at scanout (~498 MB/s of scanout read at
// 1080p60, mostly transparent HUD). ON is today's behaviour and
// the default. OFF commits the overlay plane with fb=0 - the
// plane is disabled, not merely transparent - so the cell
// prices scanout read + blend, nothing else: HUD rendering,
// commits and the video plane are untouched.
//
// OFF is a bench cell, not a flight mode: with the plane off
// there is no HUD and no menu. So the menu (and gallery /
// playback scenes) force the plane back on while they are up -
// opening the menu always shows it, and the row can be flipped
// back; closing the menu returns to the cell. A stored OFF at
// boot is therefore recoverable the same way. Pure logic,
// host-tested (tools/test/osd_overlay_test.cpp);
// display/ar9311_screen.cpp owns the commit, app/ascent_main.cpp
// the effective state.
//
// Plane shrink (a sub-screen overlay rectangle around the HUD)
// is NOT done: plane geometry is fixed full-screen today, the
// HUD's damage spans both side panels plus the centre menu,
// and whether this VO accepts a sub-screen ARGB rectangle -
// and what its scaler/blend does with one - is unverified.
// Shrinking on a guess risks a modeset-class glitch mid-flight
// for a saving the toggle cell has not priced yet. If OFF
// prices >=0.2 ms, geometry is the follow-up, benched on the
// ground first.

namespace display {

// The plane as committed: on when the setting says on, and on
// whenever a UI scene (menu, gallery, playback) is up, whatever
// the setting says.
inline bool osd_overlay_effective(bool setting_on, bool ui_scene) {
    return setting_on || ui_scene;
}

}  // namespace display
