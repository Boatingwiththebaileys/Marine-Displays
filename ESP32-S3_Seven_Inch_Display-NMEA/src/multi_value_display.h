#ifndef MULTI_VALUE_DISPLAY_H
#define MULTI_VALUE_DISPLAY_H

// Quad (2 x 2), Hex (3 x 2) and Octo (4 x 2) value screens. They use the full
// 800 px width of the panel: two rows of equal cells, each laid out like a
// quadrant of the original 480x480 Quad screen (label top-left, value in the
// middle, unit bottom-right).
//
// Slot k (0-based, left to right, top row first) takes its path, font and
// colour from screen_configs[s] via the multi_slot_* helpers in
// screen_config_c_api.h, and its label override from get_custom_label(s, k).

#include <lvgl.h>

#ifdef __cplusplus
extern "C" {
#endif

// Number of values for a display type: 4, 6, 8, or 0 if it isn't one of these.
int multi_value_count(int display_type);

// Build the screen for screen_num (0-based) with `count` values (4, 6 or 8),
// using that screen's settings. Replaces whatever multi-value screen was there.
void multi_value_display_create(int screen_num, int count);
void multi_value_display_destroy(int screen_num);

// Show a number (NAN = no data, shown as "--") or a text value in a slot.
void multi_value_display_update(int screen_num, int slot, float value,
                                const char* unit, const char* description);
void multi_value_display_update_text(int screen_num, int slot, const char* text,
                                     const char* unit, const char* description);

#ifdef __cplusplus
}
#endif

#endif // MULTI_VALUE_DISPLAY_H
