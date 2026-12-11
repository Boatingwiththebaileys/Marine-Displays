#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "lvgl.h"

// Create the anchor alarm display on the given screen (0-4).
void anchor_display_create(int screen_num);

// Update display: own-boat lat/lon, COG in degrees, SOG in m/s, depth in metres (NAN = no data).
// Called every loop tick when this display type is active.
void anchor_display_update(int screen_num, float own_lat, float own_lon,
                           float cog_deg, float sog_ms, float depth_m);

// Own position for the anchor alarm and screen: latest lat/lon and when it
// arrived (millis, 0 = never). Leaves out bad fixes. Call before the checks.
void anchor_gps_update(float lat, float lon, uint32_t pos_ms);

// Anchor alarm for this screen: beeps while the alarm is on and the boat is
// outside the circle, or the GPS is lost. Called for every anchor screen,
// shown or not, after anchor_alarm_begin().
void anchor_alarm_begin(void);
void anchor_alarm_check(int screen_num);

// Shows or hides the alarm message on top of whichever screen is showing
// (LVGL: call from the display update, not while it is paused).
void anchor_alarm_banner_update(void);

// Remove all LVGL objects for this screen.
void anchor_display_destroy(int screen_num);

// Called by main loop when a touch event hits this screen.
// x, y are raw screen coordinates (0..479).
void anchor_display_touch(int screen_num, int x, int y);

#ifdef __cplusplus
}
#endif
