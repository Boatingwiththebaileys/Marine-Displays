#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "lvgl.h"
#include <stdbool.h>
#include <stdint.h>

// Create the anchor alarm display on the given screen (0-4).
void anchor_display_create(int screen_num);

// Update display: COG in degrees, SOG in m/s, depth in metres (NAN = no data).
// The position is the one given to anchor_alarm_check(). Called every loop
// tick when this display type is active.
void anchor_display_update(int screen_num, float cog_deg, float sog_ms, float depth_m);

// Anchor alarm. Every 100 ms: anchor_alarm_begin(), then anchor_alarm_check()
// for each anchor screen, shown or not, with its latest position and when
// that arrived (millis, 0 = never).
void anchor_alarm_begin(void);
void anchor_alarm_check(int screen_num, float lat, float lon, uint32_t pos_ms);

// True while any armed anchor screen is outside its circle or has no GPS
bool anchor_alarm_active(void);

// Shows or hides the alarm banner over whichever screen is up (uses LVGL:
// call from loop())
void anchor_alarm_banner_update(void);

// Remove all LVGL objects for this screen.
void anchor_display_destroy(int screen_num);

// Called by main loop when a touch event hits this screen.
// x, y are raw screen coordinates (0..479).
void anchor_display_touch(int screen_num, int x, int y);

#ifdef __cplusplus
}
#endif
