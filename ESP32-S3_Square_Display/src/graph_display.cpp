#include "graph_display.h"
#include "ui.h"
#include "screen_config_c_api.h"
#include <Arduino.h>
#include <esp_heap_caps.h>

// Storage for graph display objects (one per screen)
static lv_obj_t* graph_charts[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};
static lv_chart_series_t* graph_series[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};
static lv_chart_series_t* graph_series_2[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};  // Second series
static lv_obj_t* unit_labels[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};
static lv_obj_t* description_labels[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};
static lv_obj_t* unit_labels_2[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};  // Second series labels
static lv_obj_t* description_labels_2[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};
static lv_obj_t* bg_panels[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};
static lv_obj_t* y_min_labels[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};
static lv_obj_t* y_max_labels[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};
static lv_obj_t* time_start_labels[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};  // "-5 min" under the chart
static lv_obj_t* time_now_labels[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};    // "now" under the chart

// Time-based sampling
// Every new point shifts the line, so the whole chart redraws: keep it to
// at most 4 points a second.
static unsigned long sample_intervals[6] = {
    250,    // 10s: sample every 250ms (40 points)
    250,    // 30s: sample every 250ms (120 points)
    500,    // 1m: sample every 500ms (120 points)
    1000,   // 5m: sample every 1s (300 points)
    2000,   // 10m: sample every 2s (300 points)
    6000    // 30m: sample every 6s (300 points)
};
static int point_counts[6] = {40, 120, 120, 300, 300, 300};
static const char* const range_names[6] = {"10 s", "30 s", "1 min", "5 min", "10 min", "30 min"};

// ── PSRAM-backed persistent graph data ──────────────────────────────
#define MAX_GRAPH_POINTS 300

typedef struct {
    int32_t  series1[MAX_GRAPH_POINTS];
    int32_t  series2[MAX_GRAPH_POINTS];
    uint16_t write_index;        // next write position (ring buffer)
    uint16_t count;              // total points written (capped at capacity)
    uint16_t point_capacity;     // matches point_counts[time_range]
    bool     has_series2;
    uint8_t  scale;              // points are value x scale (10 keeps one decimal); 0 = not set yet
    unsigned long last_sample_time;
} GraphDataBuffer;

static GraphDataBuffer* graph_buffers[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};

void graph_data_ensure_buffer(int screen_num) {
    if (screen_num < 0 || screen_num >= NUM_SCREENS) return;
    uint8_t tr = screen_configs[screen_num].graph_time_range;
    if (tr > 5) tr = 0;
    uint16_t capacity = (uint16_t)point_counts[tr];

    GraphDataBuffer* buf = graph_buffers[screen_num];
    if (buf) {
        // If capacity changed (user changed time range), reset the buffer
        if (buf->point_capacity != capacity) {
            buf->write_index = 0;
            buf->count = 0;
            buf->scale = 0;
            buf->point_capacity = capacity;
            buf->last_sample_time = 0;
        }
        return; // already allocated
    }
    buf = (GraphDataBuffer*)heap_caps_calloc(1, sizeof(GraphDataBuffer), MALLOC_CAP_SPIRAM);
    if (!buf) {
        Serial.printf("[GRAPH] PSRAM alloc failed for screen %d\n", screen_num);
        return;
    }
    buf->point_capacity = capacity;
    buf->has_series2 = (strlen(screen_configs[screen_num].graph_path_2) > 0);
    graph_buffers[screen_num] = buf;
    Serial.printf("[GRAPH] PSRAM buffer allocated for screen %d (%u pts)\n", screen_num, capacity);
}

void graph_data_free(int screen_num) {
    if (screen_num < 0 || screen_num >= NUM_SCREENS) return;
    if (graph_buffers[screen_num]) {
        heap_caps_free(graph_buffers[screen_num]);
        graph_buffers[screen_num] = NULL;
    }
}

// A point with no data (see data_timeout_sec): LVGL leaves a gap in the line
#define GRAPH_GAP ((int32_t)LV_CHART_POINT_NONE)

// Store a data point into the PSRAM ring buffer (called regardless of chart visibility)
static void graph_buffer_push(int screen_num, int32_t v1, int32_t v2, bool has_s2) {
    GraphDataBuffer* buf = graph_buffers[screen_num];
    if (!buf) return;
    buf->series1[buf->write_index] = v1;
    buf->series2[buf->write_index] = has_s2 ? v2 : 0;
    buf->has_series2 = has_s2;
    buf->write_index = (buf->write_index + 1) % buf->point_capacity;
    if (buf->count < buf->point_capacity) buf->count++;
}

// Helper to convert hex color string to lv_color_t
static lv_color_t hex_to_lv_color(const char* hex) {
    if (!hex || hex[0] != '#' || strlen(hex) != 7) {
        return lv_color_white();
    }
    unsigned long color_val = strtoul(hex + 1, NULL, 16);
    uint8_t r = (color_val >> 16) & 0xFF;
    uint8_t g = (color_val >> 8) & 0xFF;
    uint8_t b = color_val & 0xFF;
    return lv_color_make(r, g, b);
}

// Get the screen object for a given screen number (0-4)
static lv_obj_t* get_screen_obj(int screen_num) {
    switch(screen_num) {
        case 0: return ui_Screen1;
        case 1: return ui_Screen2;
        case 2: return ui_Screen3;
        case 3: return ui_Screen4;
        case 4: return ui_Screen5;
        default: return NULL;
    }
}

// Points are stored as whole numbers: x10 keeps one decimal (3.6 bar), but
// RPM, percentages and angles are whole already and can be too big for x10.
static uint8_t graph_scale_for_unit(const char* unit) {
    if (!unit || !unit[0]) return 10;
    if (strstr(unit, "RPM") || strstr(unit, "rpm") || strchr(unit, '%') || strstr(unit, "\xc2\xb0")) return 1;
    return 10;
}

static int32_t graph_point(float v, uint8_t scale) {
    if (isnan(v)) return GRAPH_GAP;
    float sv = v * (float)scale;
    if (sv > 32000.0f) sv = 32000.0f;      // keep clear of the gap marker
    if (sv < -32000.0f) sv = -32000.0f;
    return (int32_t)lroundf(sv);
}

static void set_text_if_changed(lv_obj_t* lbl, const char* txt) {
    if (!lbl || !txt) return;
    const char* cur = lv_label_get_text(lbl);
    if (cur && strcmp(cur, txt) == 0) return;   // unchanged: don't redraw it
    lv_label_set_text(lbl, txt);
}

// Y range from the lowest/highest points (gaps already skipped), with a
// little room above and below. Never below 0 when nothing is negative.
static void graph_apply_range(int n, int32_t lo, int32_t hi, uint8_t scale) {
    if (!graph_charts[n]) return;
    if (scale == 0) scale = 1;
    if (lo > hi) { lo = 0; hi = 0; }   // only gaps so far
    float margin = (float)(hi - lo) * 0.1f;
    if (margin < (float)scale) margin = (float)scale;   // at least 1 unit
    int32_t y_min = (int32_t)floorf((float)lo - margin);
    int32_t y_max = (int32_t)ceilf((float)hi + margin);
    if (lo >= 0 && y_min < 0) y_min = 0;
    lv_chart_set_range(graph_charts[n], LV_CHART_AXIS_PRIMARY_Y, y_min, y_max);
    char b[16];
    if (scale == 10) snprintf(b, sizeof(b), "%.1f", y_min / 10.0f); else snprintf(b, sizeof(b), "%d", (int)y_min);
    set_text_if_changed(y_min_labels[n], b);
    if (scale == 10) snprintf(b, sizeof(b), "%.1f", y_max / 10.0f); else snprintf(b, sizeof(b), "%d", (int)y_max);
    set_text_if_changed(y_max_labels[n], b);
}

void graph_display_create(int screen_num) {
    if (screen_num < 0 || screen_num >= NUM_SCREENS) return;
    
    lv_obj_t* screen = get_screen_obj(screen_num);
    if (!screen) return;
    
    // Clean up existing LVGL objects (PSRAM buffer is preserved)
    graph_display_destroy(screen_num);
    
    // Ensure PSRAM buffer exists for persistent data
    graph_data_ensure_buffer(screen_num);
    
    // Hide gauge elements (needles and icons)
    lv_obj_t* top_needles[] = {ui_Needle, ui_Needle2, ui_Needle3, ui_Needle4, ui_Needle5};
    lv_obj_t* bottom_needles[] = {ui_Lower_Needle, ui_Lower_Needle2, ui_Lower_Needle3, ui_Lower_Needle4, ui_Lower_Needle5};
    lv_obj_t* top_icons[] = {ui_TopIcon1, ui_TopIcon2, ui_TopIcon3, ui_TopIcon4, ui_TopIcon5};
    lv_obj_t* bottom_icons[] = {ui_BottomIcon1, ui_BottomIcon2, ui_BottomIcon3, ui_BottomIcon4, ui_BottomIcon5};
    
    if (top_needles[screen_num]) lv_obj_add_flag(top_needles[screen_num], LV_OBJ_FLAG_HIDDEN);
    if (bottom_needles[screen_num]) lv_obj_add_flag(bottom_needles[screen_num], LV_OBJ_FLAG_HIDDEN);
    if (top_icons[screen_num]) lv_obj_add_flag(top_icons[screen_num], LV_OBJ_FLAG_HIDDEN);
    if (bottom_icons[screen_num]) lv_obj_add_flag(bottom_icons[screen_num], LV_OBJ_FLAG_HIDDEN);
    
    // Get configuration for this screen
    ScreenConfig& cfg = screen_configs[screen_num];
    
    // Handle background based on background_path field
    String bg_image = String(cfg.background_path);
    if (bg_image == "Custom Color") {
        // Create solid color background panel
        bg_panels[screen_num] = lv_obj_create(screen);
        lv_obj_set_size(bg_panels[screen_num], LV_PCT(100), LV_PCT(100));
        lv_obj_set_style_bg_color(bg_panels[screen_num], hex_to_lv_color(cfg.number_bg_color), 0);
        lv_obj_set_style_bg_opa(bg_panels[screen_num], LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(bg_panels[screen_num], 0, 0);
        lv_obj_clear_flag(bg_panels[screen_num], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(bg_panels[screen_num], LV_OBJ_FLAG_CLICKABLE);
    }
    
    // Get font color — used for series 1 line and axis labels
    // If number_font_color is unset/black, fall back to green so the line is always visible
    lv_color_t font_color = hex_to_lv_color(cfg.number_font_color);
    if (font_color.ch.red <= 1 && font_color.ch.green <= 2 && font_color.ch.blue <= 1) {
        font_color = lv_color_make(0, 255, 0); // fallback: green
    }
    
    // Create description label (top left corner)
    description_labels[screen_num] = lv_label_create(screen);
    lv_label_set_text(description_labels[screen_num], "");
    lv_obj_set_size(description_labels[screen_num], 460, 36);
    lv_label_set_long_mode(description_labels[screen_num], LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_font(description_labels[screen_num], &inter_24, 0);
    lv_obj_set_style_text_color(description_labels[screen_num], font_color, 0);
    lv_obj_align(description_labels[screen_num], LV_ALIGN_TOP_LEFT, 10, 10);
    lv_obj_add_flag(description_labels[screen_num], LV_OBJ_FLAG_IGNORE_LAYOUT);
    
    // Create unit label (top right corner)
    unit_labels[screen_num] = lv_label_create(screen);
    lv_label_set_text(unit_labels[screen_num], "");
    lv_obj_set_size(unit_labels[screen_num], 200, 36);
    lv_label_set_long_mode(unit_labels[screen_num], LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_align(unit_labels[screen_num], LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(unit_labels[screen_num], &inter_24, 0);
    lv_obj_set_style_text_color(unit_labels[screen_num], font_color, 0);
    lv_obj_align(unit_labels[screen_num], LV_ALIGN_TOP_RIGHT, -10, 10);
    lv_obj_add_flag(unit_labels[screen_num], LV_OBJ_FLAG_IGNORE_LAYOUT);
    
    // Create LVGL chart (centered, takes up most of the screen)
    graph_charts[screen_num] = lv_chart_create(screen);
    // Charts are clickable by default, which swallowed touches meant for the
    // screen's swipe layer underneath. The chart doesn't use touch, so let
    // presses pass through to allow swiping between screens.
    lv_obj_clear_flag(graph_charts[screen_num], LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(graph_charts[screen_num], 440, 340);  // Room for labels above and the time below
    lv_obj_align(graph_charts[screen_num], LV_ALIGN_CENTER, 0, 0);
    
    // Configure chart type based on configuration
    lv_chart_type_t chart_type = LV_CHART_TYPE_LINE;  // Default
    if (cfg.graph_chart_type == 1) {
        chart_type = LV_CHART_TYPE_BAR;
    } else if (cfg.graph_chart_type == 2) {
        chart_type = LV_CHART_TYPE_SCATTER;
    }
    lv_chart_set_type(graph_charts[screen_num], chart_type);
    
    // Set point count based on time range selection
    uint8_t time_range = cfg.graph_time_range;
    if (time_range > 5) time_range = 0;  // Safety check
    int points = point_counts[time_range];
    lv_chart_set_point_count(graph_charts[screen_num], points);
    
    // Start with default range (will auto-adjust)
    lv_chart_set_range(graph_charts[screen_num], LV_CHART_AXIS_PRIMARY_Y, 0, 100);
    
    // Style the chart
    lv_obj_set_style_bg_color(graph_charts[screen_num], lv_color_black(), 0);
    lv_obj_set_style_bg_opa(graph_charts[screen_num], LV_OPA_50, 0);
    lv_obj_set_style_border_width(graph_charts[screen_num], 0, 0);  // No border
    lv_obj_set_style_pad_all(graph_charts[screen_num], 10, 0);
    
    // Grid lines - half brightness of main color
    uint8_t r = (font_color.ch.red >> 1);    // Divide by 2 for half brightness
    uint8_t g = (font_color.ch.green >> 1);
    uint8_t b = (font_color.ch.blue >> 1);
    lv_color_t grid_color = lv_color_make(r, g, b);
    
    lv_obj_set_style_line_color(graph_charts[screen_num], grid_color, LV_PART_MAIN);
    lv_obj_set_style_line_width(graph_charts[screen_num], 1, LV_PART_MAIN);
    
    lv_chart_set_div_line_count(graph_charts[screen_num], 5, 10);  // 5 horizontal, 10 vertical grid lines
    
    // Add first data series (line color matches font color)
    graph_series[screen_num] = lv_chart_add_series(graph_charts[screen_num], font_color, LV_CHART_AXIS_PRIMARY_Y);
    
    // Add second series if path is configured
    bool has_series_2 = (strlen(cfg.graph_path_2) > 0);
    if (has_series_2) {
        lv_color_t series_2_color = hex_to_lv_color(cfg.graph_color_2);
        graph_series_2[screen_num] = lv_chart_add_series(graph_charts[screen_num], series_2_color, LV_CHART_AXIS_PRIMARY_Y);
    }
    
    // Set series style based on chart type
    if (cfg.graph_chart_type == 0) {  // Line chart
        lv_obj_set_style_line_width(graph_charts[screen_num], 3, LV_PART_ITEMS);
        lv_obj_set_style_size(graph_charts[screen_num], 0, LV_PART_INDICATOR);  // Hide point markers
    } else if (cfg.graph_chart_type == 1) {  // Bar chart
        lv_obj_set_style_size(graph_charts[screen_num], 0, LV_PART_INDICATOR);  // No point markers
    } else if (cfg.graph_chart_type == 2) {  // Scatter plot
        lv_obj_set_style_size(graph_charts[screen_num], 8, LV_PART_INDICATOR);  // Show point markers
        lv_obj_set_style_line_width(graph_charts[screen_num], 0, LV_PART_ITEMS); // No connecting lines
    }
    
    // Restore data from PSRAM buffer if available, otherwise start empty
    GraphDataBuffer* buf = graph_buffers[screen_num];
    int32_t restored_lo = 0, restored_hi = 0;
    bool restored = false;
    if (buf && buf->count > 0) {
        // Replay buffered data in chronological order
        int num_points = (buf->count < buf->point_capacity) ? buf->count : buf->point_capacity;
        int start = (buf->count < buf->point_capacity) ? 0 : buf->write_index;
        
        // Leave the start of the line empty if the buffer has fewer points than the chart
        for (int i = 0; i < points - num_points; i++) {
            lv_chart_set_next_value(graph_charts[screen_num], graph_series[screen_num], GRAPH_GAP);
            if (has_series_2 && graph_series_2[screen_num]) {
                lv_chart_set_next_value(graph_charts[screen_num], graph_series_2[screen_num], GRAPH_GAP);
            }
        }
        
        // Replay actual data points (gaps are skipped for the range)
        int32_t actual_min = INT32_MAX;
        int32_t actual_max = INT32_MIN;
        for (int i = 0; i < num_points; i++) {
            int idx = (start + i) % buf->point_capacity;
            int32_t v1 = buf->series1[idx];
            lv_chart_set_next_value(graph_charts[screen_num], graph_series[screen_num], v1);
            if (v1 != GRAPH_GAP) {
                if (v1 < actual_min) actual_min = v1;
                if (v1 > actual_max) actual_max = v1;
            }
            if (has_series_2 && graph_series_2[screen_num]) {
                int32_t v2 = buf->series2[idx];
                lv_chart_set_next_value(graph_charts[screen_num], graph_series_2[screen_num], v2);
                if (v2 != GRAPH_GAP) {
                    if (v2 < actual_min) actual_min = v2;
                    if (v2 > actual_max) actual_max = v2;
                }
            }
        }
        if (actual_min > actual_max) { actual_min = 0; actual_max = 0; }   // only gaps so far
        
        // Y-axis range from restored data (labels are created below)
        restored_lo = actual_min;
        restored_hi = actual_max;
        restored = true;
        
        Serial.printf("[GRAPH] Restored %d points from PSRAM for screen %d\n", num_points, screen_num);
    } else {
        // No buffered data — start with an empty line
        for (int i = 0; i < points; i++) {
            lv_chart_set_next_value(graph_charts[screen_num], graph_series[screen_num], GRAPH_GAP);
            if (has_series_2) {
                lv_chart_set_next_value(graph_charts[screen_num], graph_series_2[screen_num], GRAPH_GAP);
            }
        }
    }
    
    // Create Y-axis labels (min and max values)
    y_min_labels[screen_num] = lv_label_create(screen);
    lv_label_set_text(y_min_labels[screen_num], "0");
    lv_obj_set_style_text_font(y_min_labels[screen_num], &inter_16, 0);
    lv_obj_set_style_text_color(y_min_labels[screen_num], font_color, 0);
    lv_obj_align_to(y_min_labels[screen_num], graph_charts[screen_num], LV_ALIGN_BOTTOM_LEFT, 2, -2);
    
    y_max_labels[screen_num] = lv_label_create(screen);
    lv_label_set_text(y_max_labels[screen_num], "100");
    lv_obj_set_style_text_font(y_max_labels[screen_num], &inter_16, 0);
    lv_obj_set_style_text_color(y_max_labels[screen_num], font_color, 0);
    lv_obj_align_to(y_max_labels[screen_num], graph_charts[screen_num], LV_ALIGN_TOP_LEFT, 2, 2);

    // Time along the bottom: how far back the left edge is, and "now" on the right
    {
        char tb[16];
        snprintf(tb, sizeof(tb), "-%s", range_names[time_range]);
        time_start_labels[screen_num] = lv_label_create(screen);
        lv_label_set_text(time_start_labels[screen_num], tb);
        lv_obj_set_style_text_font(time_start_labels[screen_num], &inter_16, 0);
        lv_obj_set_style_text_color(time_start_labels[screen_num], font_color, 0);
        lv_obj_align_to(time_start_labels[screen_num], graph_charts[screen_num], LV_ALIGN_OUT_BOTTOM_LEFT, 2, 2);

        time_now_labels[screen_num] = lv_label_create(screen);
        lv_label_set_text(time_now_labels[screen_num], "now");
        lv_obj_set_style_text_font(time_now_labels[screen_num], &inter_16, 0);
        lv_obj_set_style_text_color(time_now_labels[screen_num], font_color, 0);
        lv_obj_align_to(time_now_labels[screen_num], graph_charts[screen_num], LV_ALIGN_OUT_BOTTOM_RIGHT, -2, 2);
    }
    if (restored) graph_apply_range(screen_num, restored_lo, restored_hi, buf ? buf->scale : 1);
    
    // Create second series labels at bottom if configured
    if (has_series_2) {
        description_labels_2[screen_num] = lv_label_create(screen);
        lv_label_set_text(description_labels_2[screen_num], "");
        lv_obj_set_size(description_labels_2[screen_num], 240, 30);
        lv_label_set_long_mode(description_labels_2[screen_num], LV_LABEL_LONG_CLIP);
        lv_obj_set_style_text_font(description_labels_2[screen_num], &inter_24, 0);
        lv_obj_set_style_text_color(description_labels_2[screen_num], hex_to_lv_color(cfg.graph_color_2), 0);
        lv_obj_align(description_labels_2[screen_num], LV_ALIGN_BOTTOM_LEFT, 10, -10);
        lv_obj_add_flag(description_labels_2[screen_num], LV_OBJ_FLAG_IGNORE_LAYOUT);
        
        unit_labels_2[screen_num] = lv_label_create(screen);
        lv_label_set_text(unit_labels_2[screen_num], "");
        lv_obj_set_size(unit_labels_2[screen_num], 200, 30);
        lv_label_set_long_mode(unit_labels_2[screen_num], LV_LABEL_LONG_CLIP);
        lv_obj_set_style_text_align(unit_labels_2[screen_num], LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_style_text_font(unit_labels_2[screen_num], &inter_24, 0);
        lv_obj_set_style_text_color(unit_labels_2[screen_num], hex_to_lv_color(cfg.graph_color_2), 0);
        lv_obj_align(unit_labels_2[screen_num], LV_ALIGN_BOTTOM_RIGHT, -10, -10);
        lv_obj_add_flag(unit_labels_2[screen_num], LV_OBJ_FLAG_IGNORE_LAYOUT);
    }
}

void graph_display_update(int screen_num, float value, const char* unit, const char* description,
                          float value2, const char* unit2, const char* description2) {
    if (screen_num < 0 || screen_num >= NUM_SCREENS) return;
    
    // Ensure PSRAM buffer exists (may be called for background screens without chart)
    graph_data_ensure_buffer(screen_num);
    GraphDataBuffer* pbuf = graph_buffers[screen_num];
    
    // Series 2 is set up when it has a path; NAN means no data (a gap)
    bool has_series_2 = (strlen(screen_configs[screen_num].graph_path_2) > 0);
    bool chart_visible = (graph_charts[screen_num] != NULL && graph_series[screen_num] != NULL);
    
    // Check if enough time has passed based on selected time range
    uint8_t time_range = screen_configs[screen_num].graph_time_range;
    if (time_range > 5) time_range = 0;
    
    unsigned long now = millis();
    unsigned long interval = sample_intervals[time_range];
    
    // Use the PSRAM buffer's timing if available, fall back to millis check
    unsigned long last_time = pbuf ? pbuf->last_sample_time : 0;
    
    // Only add a new sample if enough time has elapsed
    if (last_time == 0 || (now - last_time) >= interval) {
        if (pbuf) pbuf->last_sample_time = now;
        
        // The scale is fixed by the first real point, from its unit
        uint8_t scale = graph_scale_for_unit(unit);
        if (pbuf) {
            if (pbuf->scale == 0 && !isnan(value)) pbuf->scale = scale;
            scale = pbuf->scale ? pbuf->scale : scale;
        }
        int32_t scaled_value = graph_point(value, scale);
        int32_t scaled_value2 = !has_series_2 ? 0 : graph_point(value2, scale);
        
        // Always store to PSRAM ring buffer
        graph_buffer_push(screen_num, scaled_value, scaled_value2, has_series_2);
        
        // If chart is visible, update LVGL objects too
        if (chart_visible) {
            bool chart_has_s2 = (graph_series_2[screen_num] != NULL && has_series_2);
            
            // Update description label (keep the last one while there's no data)
            if (description && !isnan(value)) {
                set_text_if_changed(description_labels[screen_num], description);
            }
            
            // Update unit label
            if (unit && !isnan(value)) {
                set_text_if_changed(unit_labels[screen_num], unit);
            }
            
            // Update second series labels if present
            if (chart_has_s2 && !isnan(value2)) {
                set_text_if_changed(description_labels_2[screen_num], description2);
                set_text_if_changed(unit_labels_2[screen_num], unit2);
            }
            
            // Add new values to chart
            lv_chart_set_next_value(graph_charts[screen_num], graph_series[screen_num], scaled_value);
            
            if (chart_has_s2) {
                lv_chart_set_next_value(graph_charts[screen_num], graph_series_2[screen_num], scaled_value2);
            }
            
            // Recalculate min/max from actual chart data (so range can shrink when data decreases)
            uint16_t point_count = lv_chart_get_point_count(graph_charts[screen_num]);
            lv_coord_t* y_array = lv_chart_get_y_array(graph_charts[screen_num], graph_series[screen_num]);
            
            // Find min/max over both series, skipping gaps
            int32_t actual_min = INT32_MAX;
            int32_t actual_max = INT32_MIN;
            for (uint16_t i = 0; i < point_count; i++) {
                if (y_array[i] == GRAPH_GAP) continue;
                if (y_array[i] < actual_min) actual_min = y_array[i];
                if (y_array[i] > actual_max) actual_max = y_array[i];
            }
            if (chart_has_s2) {
                lv_coord_t* y_array2 = lv_chart_get_y_array(graph_charts[screen_num], graph_series_2[screen_num]);
                for (uint16_t i = 0; i < point_count; i++) {
                    if (y_array2[i] == GRAPH_GAP) continue;
                    if (y_array2[i] < actual_min) actual_min = y_array2[i];
                    if (y_array2[i] > actual_max) actual_max = y_array2[i];
                }
            }
            graph_apply_range(screen_num, actual_min, actual_max, scale);
            
            lv_chart_refresh(graph_charts[screen_num]);
        }
    }
}

void graph_display_destroy(int screen_num) {
    if (screen_num < 0 || screen_num >= NUM_SCREENS) return;
    
    if (graph_charts[screen_num]) {
        lv_obj_del(graph_charts[screen_num]);
        graph_charts[screen_num] = NULL;
        graph_series[screen_num] = NULL;    // Series deleted with chart
        graph_series_2[screen_num] = NULL;  // Series deleted with chart
    }
    
    if (unit_labels[screen_num]) {
        lv_obj_del(unit_labels[screen_num]);
        unit_labels[screen_num] = NULL;
    }
    
    if (description_labels[screen_num]) {
        lv_obj_del(description_labels[screen_num]);
        description_labels[screen_num] = NULL;
    }
    
    // These were missing — they are children of screen not chart, so survive chart deletion
    if (unit_labels_2[screen_num]) {
        lv_obj_del(unit_labels_2[screen_num]);
        unit_labels_2[screen_num] = NULL;
    }
    
    if (description_labels_2[screen_num]) {
        lv_obj_del(description_labels_2[screen_num]);
        description_labels_2[screen_num] = NULL;
    }
    
    if (y_min_labels[screen_num]) {
        lv_obj_del(y_min_labels[screen_num]);
        y_min_labels[screen_num] = NULL;
    }
    
    if (y_max_labels[screen_num]) {
        lv_obj_del(y_max_labels[screen_num]);
        y_max_labels[screen_num] = NULL;
    }
    if (time_start_labels[screen_num]) {
        lv_obj_del(time_start_labels[screen_num]);
        time_start_labels[screen_num] = NULL;
    }
    if (time_now_labels[screen_num]) {
        lv_obj_del(time_now_labels[screen_num]);
        time_now_labels[screen_num] = NULL;
    }
    
    if (bg_panels[screen_num]) {
        lv_obj_del(bg_panels[screen_num]);
        bg_panels[screen_num] = NULL;
    }
    
    // NOTE: PSRAM buffer is intentionally NOT freed here so data
    // persists across screen switches and can be restored later.
}
