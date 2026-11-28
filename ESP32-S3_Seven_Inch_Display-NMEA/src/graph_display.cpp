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

// Time-based sampling
static unsigned long sample_intervals[6] = {
    100,    // 10s: sample every 100ms (100 points)
    100,    // 30s: sample every 100ms (300 points)
    200,    // 1m: sample every 200ms (300 points)
    1000,   // 5m: sample every 1s (300 points)
    2000,   // 10m: sample every 2s (300 points)
    6000    // 30m: sample every 6s (300 points)
};
static int point_counts[6] = {100, 300, 300, 300, 300, 300};

// ── PSRAM-backed persistent graph data ──────────────────────────────
#define MAX_GRAPH_POINTS 300

typedef struct {
    int32_t  series1[MAX_GRAPH_POINTS];
    int32_t  series2[MAX_GRAPH_POINTS];
    uint16_t write_index;        // next write position (ring buffer)
    uint16_t count;              // total points written (capped at capacity)
    uint16_t point_capacity;     // matches point_counts[time_range]
    bool     has_series2;
    unsigned long last_sample_time;
} GraphDataBuffer;

static GraphDataBuffer* graph_buffers[NUM_SCREENS] = {NULL, NULL, NULL, NULL, NULL};

// A series is shown if its path is set ("" or "0" = None)
static bool series_on(const char* path) {
    return path && path[0] != '\0' && strcmp(path, "0") != 0;
}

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
    buf->has_series2 = series_on(screen_configs[screen_num].graph_path_2);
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
    
    // Series set to None: no line, no labels, and the chart takes their space
    // (series 1's labels are above the chart, series 2's below)
    const bool s1_on = series_on(cfg.number_path);
    const bool has_series_2 = series_on(cfg.graph_path_2);
    const int chart_top = s1_on ? 56 : 10;
    const int chart_bottom = has_series_2 ? UI_SCR_H - 46 : UI_SCR_H - 10;

    // Create description label (top left corner)
    if (s1_on) {
    description_labels[screen_num] = lv_label_create(screen);
    lv_label_set_text(description_labels[screen_num], "");
    lv_obj_set_size(description_labels[screen_num], UI_SCR_W - 20, 36);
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
    } // s1_on

    // Create LVGL chart: full width less the 20 px margins, between the labels
    graph_charts[screen_num] = lv_chart_create(screen);
    lv_obj_set_size(graph_charts[screen_num], UI_SCR_W - 40, chart_bottom - chart_top);
    lv_obj_set_pos(graph_charts[screen_num], 20, chart_top);
    // Charts take touches by default; this one covers most of the screen, so
    // let swipes through to the screen's swipe overlay.
    lv_obj_clear_flag(graph_charts[screen_num], LV_OBJ_FLAG_CLICKABLE);
    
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
    
    // Add first data series (line color matches font color); hidden if None,
    // but kept so the rest of this file can rely on it
    graph_series[screen_num] = lv_chart_add_series(graph_charts[screen_num], font_color, LV_CHART_AXIS_PRIMARY_Y);
    if (!s1_on) lv_chart_hide_series(graph_charts[screen_num], graph_series[screen_num], true);

    // Add second series if path is configured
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
    
    // Restore data from PSRAM buffer if available, otherwise initialize to 0
    GraphDataBuffer* buf = graph_buffers[screen_num];
    if (buf && buf->count > 0) {
        // Replay buffered data in chronological order
        int num_points = (buf->count < buf->point_capacity) ? buf->count : buf->point_capacity;
        int start = (buf->count < buf->point_capacity) ? 0 : buf->write_index;
        
        // Fill leading zeros if buffer has fewer points than chart capacity
        for (int i = 0; i < points - num_points; i++) {
            lv_chart_set_next_value(graph_charts[screen_num], graph_series[screen_num], 0);
            if (has_series_2 && graph_series_2[screen_num]) {
                lv_chart_set_next_value(graph_charts[screen_num], graph_series_2[screen_num], 0);
            }
        }
        
        // Replay actual data points (the range from the series shown)
        int32_t actual_min = INT32_MAX;
        int32_t actual_max = INT32_MIN;
        for (int i = 0; i < num_points; i++) {
            int idx = (start + i) % buf->point_capacity;
            int32_t v1 = buf->series1[idx];
            lv_chart_set_next_value(graph_charts[screen_num], graph_series[screen_num], v1);
            if (s1_on && v1 < actual_min) actual_min = v1;
            if (s1_on && v1 > actual_max) actual_max = v1;
            if (has_series_2 && graph_series_2[screen_num]) {
                int32_t v2 = buf->series2[idx];
                lv_chart_set_next_value(graph_charts[screen_num], graph_series_2[screen_num], v2);
                if (v2 < actual_min) actual_min = v2;
                if (v2 > actual_max) actual_max = v2;
            }
        }
        
        if (actual_min > actual_max) { actual_min = 0; actual_max = 0; }   // nothing shown
        // Set Y-axis range from restored data
        float range = (float)(actual_max - actual_min);
        float margin = range * 0.1f;
        if (margin < 1.0f) margin = 1.0f;
        int32_t y_min = (int32_t)((float)actual_min - margin);
        int32_t y_max = (int32_t)((float)actual_max + margin);
        lv_chart_set_range(graph_charts[screen_num], LV_CHART_AXIS_PRIMARY_Y, y_min, y_max);
        
        Serial.printf("[GRAPH] Restored %d points from PSRAM for screen %d\n", num_points, screen_num);
    } else {
        // No buffered data — initialize all points to 0
        for (int i = 0; i < points; i++) {
            lv_chart_set_next_value(graph_charts[screen_num], graph_series[screen_num], 0);
            if (has_series_2) {
                lv_chart_set_next_value(graph_charts[screen_num], graph_series_2[screen_num], 0);
            }
        }
    }
    
    // Create Y-axis labels (min and max values)
    y_min_labels[screen_num] = lv_label_create(screen);
    lv_label_set_text(y_min_labels[screen_num], "0");
    lv_obj_set_style_text_font(y_min_labels[screen_num], &inter_16, 0);
    lv_obj_set_style_text_color(y_min_labels[screen_num], font_color, 0);
    lv_obj_set_pos(y_min_labels[screen_num], 5, chart_bottom - 30);    // bottom left of chart
    
    y_max_labels[screen_num] = lv_label_create(screen);
    lv_label_set_text(y_max_labels[screen_num], "100");
    lv_obj_set_style_text_font(y_max_labels[screen_num], &inter_16, 0);
    lv_obj_set_style_text_color(y_max_labels[screen_num], font_color, 0);
    lv_obj_set_pos(y_max_labels[screen_num], 5, chart_top + 10);       // top left of chart
    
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
    
    bool has_series_2 = (!isnan(value2));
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
        
        int32_t scaled_value = isnan(value) ? 0 : (int32_t)value;
        int32_t scaled_value2 = has_series_2 ? (int32_t)value2 : 0;
        
        // Always store to PSRAM ring buffer
        graph_buffer_push(screen_num, scaled_value, scaled_value2, has_series_2);
        
        // If chart is visible, update LVGL objects too
        if (chart_visible) {
            bool chart_has_s2 = (graph_series_2[screen_num] != NULL && has_series_2);
            
            // Update description label
            if (description_labels[screen_num] && description) {
                lv_label_set_text(description_labels[screen_num], description);
            }
            
            // Update unit label
            if (unit_labels[screen_num] && unit) {
                lv_label_set_text(unit_labels[screen_num], unit);
            }
            
            // Update second series labels if present
            if (chart_has_s2) {
                if (description_labels_2[screen_num] && description2) {
                    lv_label_set_text(description_labels_2[screen_num], description2);
                }
                if (unit_labels_2[screen_num] && unit2) {
                    lv_label_set_text(unit_labels_2[screen_num], unit2);
                }
            }
            
            // Add new values to chart
            lv_chart_set_next_value(graph_charts[screen_num], graph_series[screen_num], scaled_value);
            
            if (chart_has_s2) {
                lv_chart_set_next_value(graph_charts[screen_num], graph_series_2[screen_num], scaled_value2);
            }
            
            // Recalculate min/max from actual chart data (so range can shrink when data decreases)
            uint16_t point_count = lv_chart_get_point_count(graph_charts[screen_num]);
            lv_coord_t* y_array = lv_chart_get_y_array(graph_charts[screen_num], graph_series[screen_num]);
            
            // Range from the series shown (series 1 is hidden when set to None)
            const bool s1_on = series_on(screen_configs[screen_num].number_path);
            lv_coord_t actual_min = LV_COORD_MAX;
            lv_coord_t actual_max = LV_COORD_MIN;
            for (uint16_t i = 0; s1_on && i < point_count; i++) {
                if (y_array[i] < actual_min) actual_min = y_array[i];
                if (y_array[i] > actual_max) actual_max = y_array[i];
            }
            
            // Include second series if present
            if (chart_has_s2) {
                lv_coord_t* y_array2 = lv_chart_get_y_array(graph_charts[screen_num], graph_series_2[screen_num]);
                for (uint16_t i = 0; i < point_count; i++) {
                    if (y_array2[i] < actual_min) actual_min = y_array2[i];
                    if (y_array2[i] > actual_max) actual_max = y_array2[i];
                }
            }
            
            if (actual_min > actual_max) { actual_min = 0; actual_max = 0; }   // nothing shown
            // Add 10% margin to range for better visualization.
            // Ensure minimum 1-unit margin so the chart is never set to [N, N]
            float range_f = (float)(actual_max - actual_min);
            float margin = range_f * 0.1f;
            if (margin < 1.0f) margin = 1.0f;
            int32_t y_min = (int32_t)((float)actual_min - margin);
            int32_t y_max = (int32_t)((float)actual_max + margin);

            // Diagnostic: log every 5s so we can see what the chart is actually doing
            static unsigned long last_chart_log[5] = {0,0,0,0,0};
            unsigned long now_cl = millis();
            if (now_cl - last_chart_log[screen_num] > 5000) {
                last_chart_log[screen_num] = now_cl;
                Serial.printf("[CHART] s=%d val1=%.2f(->%d) val2=%.2f(->%d) actual=[%d,%d] range=[%d,%d]\n",
                    screen_num, value, (int)value,
                    isnan(value2) ? 0.0f : value2, chart_has_s2 ? (int)value2 : -999,
                    (int)actual_min, (int)actual_max, (int)y_min, (int)y_max);
                Serial.flush();
            }

            // Update Y-axis range
            lv_chart_set_range(graph_charts[screen_num], LV_CHART_AXIS_PRIMARY_Y, y_min, y_max);
            
            // Update Y-axis labels
            if (y_min_labels[screen_num]) {
                char lbuf[16];
                snprintf(lbuf, sizeof(lbuf), "%d", y_min);
                lv_label_set_text(y_min_labels[screen_num], lbuf);
            }
            if (y_max_labels[screen_num]) {
                char lbuf[16];
                snprintf(lbuf, sizeof(lbuf), "%d", y_max);
                lv_label_set_text(y_max_labels[screen_num], lbuf);
            }
            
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
    
    if (bg_panels[screen_num]) {
        lv_obj_del(bg_panels[screen_num]);
        bg_panels[screen_num] = NULL;
    }
    
    // NOTE: PSRAM buffer is intentionally NOT freed here so data
    // persists across screen switches and can be restored later.
}
