#ifndef DIAL_DISPLAY_H
#define DIAL_DISPLAY_H

// Dial screens: a general-purpose round gauge, drawn rather than an image.
// DISPLAY_TYPE_DIAL shows one, DISPLAY_TYPE_DIAL2 two side by side. Each has a
// scale between two needle angles (optionally bent through a set angle for
// 0), numbered ticks and small ticks, coloured sectors, a needle, the value in
// a disc in the middle, and markers at the highest and lowest value since its
// round Reset button was pressed (or start-up), with their values. Each
// dial is set in ScreenConfig::dial / dial2 (see screen_config_c_api.h).

#include <lvgl.h>

#ifdef __cplusplus
extern "C" {
#endif

void dial_display_create(int screen_num);    // 0-based; one or two dials, by the display type
void dial_display_destroy(int screen_num);

// Dial `unit` (0 = the only / left one, 1 = right): the value as shown
// (value: NAN = no data; text: formatted, "--" for none; unit and label as
// the value screens show them). Call often (every 100 ms) while the screen is
// shown: it also moves a smoothed needle along.
void dial_display_update(int screen_num, int unit, float value, const char* text, const char* value_unit,
                         const char* label);

// A reading for the highest / lowest since the last reset (NAN = no data).
// Call for every dial, shown or not, so they're kept while it's out of sight.
void dial_peak_sample(int screen_num, int unit, float value);
void dial_peak_reset(int screen_num, int unit);

#ifdef __cplusplus
}
#endif

#endif // DIAL_DISPLAY_H
