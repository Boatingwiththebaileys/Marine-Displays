#pragma once
// graph_display.h — the Graph screen: one or two fields over time (10 s to
// 30 min), as a line, bar or scatter chart.
//
// Readings are kept in PSRAM per screen, also while another screen is shown
// (main.cpp feeds every Graph screen), so the graph is full when you swipe
// back to it. They start again when either field is changed.

#ifdef __cplusplus
extern "C" {
#endif

#include "lvgl.h"
#include <stdint.h>

// One series as main.cpp reads it
typedef struct {
    float value;            // in display units, as graphed (NAN = no data)
    const char* text;       // the value as shown: the decimals setting, "045°", "--"
    const char* unit;       // display unit ("kn"); "" for angles and text
    const char* label;      // field description, or the label override
} GraphSeries;

void graph_display_create(int screen_num);
// A reading for each series (NULL = set to None). Call often (every 100 ms):
// a point is kept once per sample interval of the time range.
void graph_display_update(int screen_num, const GraphSeries* s1, const GraphSeries* s2);
void graph_display_destroy(int screen_num);

// PSRAM-backed graph data (kept across screen switches)
void graph_data_ensure_buffer(int screen_num);
void graph_data_free(int screen_num);

#ifdef __cplusplus
}
#endif
