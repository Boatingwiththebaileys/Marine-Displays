#ifndef NAV_DISPLAY_H
#define NAV_DISPLAY_H

// Navigation screen: a classic aircraft-style attitude indicator (pitch and
// roll) in the middle, a moving tape down each side with a small readout
// above and below it, and a heading tape across the bottom.
//
// Which data each part shows is set per screen in nav_path[] (see the NAV_*
// field indices in screen_config_c_api.h); main.cpp reads the values and
// passes them in here.

#include <lvgl.h>

#ifdef __cplusplus
extern "C" {
#endif

// Data older than this shows as no data
#define NAV_STALE_MS 5000

void nav_display_create(int screen_num);    // 0-based
void nav_display_destroy(int screen_num);

// Changes each time a screen is (re)built (settings saved): the caller then
// sends every value again rather than only those that have newly arrived.
uint32_t nav_display_build_id(int screen_num);

// Pitch (bow up +) and roll (starboard down +) in degrees. valid = 0 shows a
// "no attitude data" flag over a level horizon.
void nav_display_set_attitude(int screen_num, float pitch_deg, float roll_deg, int valid);

// Side tape: side 0 = left, 1 = right. value NAN = no data.
// range > 0 fixes the span of values shown down the tape; 0 = automatic.
// text: what the readout box shows (e.g. "045°"); NULL = the value, formatted.
void nav_display_set_tape(int screen_num, int side, float value, float range,
                          const char* unit, const char* desc, const char* text);

// Pitch and roll in degrees from the screen's chosen sources (nav_att_path),
// before the Set Level offsets; NAN where a source is off or has no fresh
// data. Returns 1 if either has data.
int nav_read_attitude(int screen_num, float* pitch_deg, float* roll_deg);

// Waterfall graph behind a side tape (nav_graph_on) and/or its stat
// (nav_graph_stat): a sample of that tape's value (NAN = no data). Call
// often (e.g. every 100 ms) for every Navigation screen, shown or not; a
// sample is kept only every time range / 100, so there's history when the
// screen is shown.
void nav_graph_sample(int screen_num, int side, float value);

// The boat's speed (m/s) and heading (degrees), for a ground grid that moves
// (NAV_GRID_MOVE); NAN = not known. The heading tape's heading is used in
// place of heading_deg when it has one. Call often while the screen is shown.
void nav_display_set_motion(int screen_num, float speed_mps, float heading_deg);

// Heading tape, degrees (NAN = no data)
void nav_display_set_heading(int screen_num, float heading_deg, const char* desc);

// Small readout: field = NAV_LEFT_TOP .. NAV_RIGHT_BOTTOM. text is already
// formatted ("--" for no data).
void nav_display_set_field(int screen_num, int field, const char* text,
                           const char* unit, const char* desc);

#ifdef __cplusplus
}
#endif

#endif // NAV_DISPLAY_H
