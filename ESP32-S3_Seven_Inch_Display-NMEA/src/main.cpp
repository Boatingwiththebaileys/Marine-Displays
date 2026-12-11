#include "psram_alloc.h"
#include <Preferences.h>
#include "tap_reset.h"
#include "power_key.h"
#include <esp_err.h>
#include <WiFi.h>
// Global test mode flag: disables live data updates when true
bool test_mode = false;
#include <Arduino.h>

// loop() task stack: 32 KB. The web config handlers run on this task
// (synchronous WebServer) and handle_gauges_page() builds ~800 lines of HTML,
// so its whole call depth comes off this stack. The Arduino default is 8 KB,
// and -DCONFIG_ARDUINO_LOOP_STACK_SIZE in platformio.ini can't change it (the
// SDK's sdkconfig.h overrides it). The [MEM] log prints how much is left.
SET_LOOP_TASK_STACK_SIZE(32 * 1024);
#include "I2C_Driver.h"
#include "TCA9554PWR.h"
#include "Display_ST7701.h"
#include "Touch_GT911.h"
#include "LVGL_Driver.h"
#include "SD_Card.h"
#include "ui.h"
#include "ui_Settings.h"
#include "signalk_config.h"
#include "nmea2000_config.h"
#include "nmea0183.h"
#include "screen_config_c_api.h"
#include "network_setup.h"
#include "gauge_config.h"
#include "needle_style.h"
#include "number_display.h"
#include "dual_number_display.h"
#include "multi_value_display.h"
#include "nav_display.h"
#include "dial_display.h"
#include "config_backup.h"
#include "value_label.h"   // format_value_text
#include "screen_sources.h"
#include "nmea0183_fields.h"
#include "imu_i2c.h"
#include "imu_cal_screen.h"
#include "gauge_number_display.h"
#include "graph_display.h"
#include "position_display.h"
#include "compass_display.h"
#include "wind_display.h"
#include "ais_display.h"
#include "attitude_display.h"
#include "anchor_display.h"
#include "unit_convert.h"
#include "version.h"
#include "RTC_PCF85063.h"
#ifdef __cplusplus
extern "C" {
#endif
void show_fallback_error_screen_if_needed();
#ifdef __cplusplus
}
#endif

// Apply visuals at runtime (hot-update) helper from sensESP_setup
bool apply_all_screen_visuals();
bool apply_screen_visuals_for_one(int s);
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rgb565_decoder.h"  // Custom decoder for binary RGB565 images
#include "driver/spi_master.h"

// External UI elements (per-screen icons are declared in ui_ScreenN.h via ui.h)

// Screen-off power saving state
bool     g_screen_is_off      = false;
uint32_t g_last_activity_ms   = 0;   // updated on touch; also used by LVGL_Driver

// Animation state tracking
static int16_t current_needle_angle = 0;
static int16_t current_lower_needle_angle = 0;

// Global needle angle tracking for all screens (1-based: Screen1..Screen5)
int16_t last_top_angle[6] = {0, 0, 0, 0, 0, 0};     // [screen] - all start at 0°
int16_t last_bottom_angle[6] = {0, 180, 180, 180, 180, 180};  // [screen] - all start at 180°

// Buzzer alert function is implemented in `src/ui_Settings.cpp`.
// The stub was removed to avoid duplicate definitions.

// Buzzer runtime state (moved to file-scope so settings can signal immediate re-eval)
unsigned long last_buzzer_time = 0;
bool first_run_buzzer = true;
static unsigned long last_alarm_log_time = 0;  // rate-limit alarm serial output
#define ALARM_LOG_INTERVAL_MS 5000

// Animation callback for upper needle
static void needle_anim_cb(void * var, int32_t v) {
    lv_obj_t* needle = (lv_obj_t*)var;
    if (needle != NULL) {
        // Determine which screen/gauge this needle object corresponds to
        int screen = 0;
        int gauge = 0; // 0 = top
        if (needle == ui_Needle) { screen = 0; gauge = 0; }
        else if (needle == ui_Needle2) { screen = 1; gauge = 0; }
        else if (needle == ui_Needle3) { screen = 2; gauge = 0; }
        else if (needle == ui_Needle4) { screen = 3; gauge = 0; }
        else if (needle == ui_Needle5) { screen = 4; gauge = 0; }

        NeedleStyle s = get_needle_style(screen, gauge);
        float rad = (v - 90) * PI / 180.0f;
        static lv_point_t points[2];
        points[0].x = ui_round_x(s.cx + s.inner * cos(rad));   // onto the squashed dial (see ui.h)
        points[0].y = s.cy + (int16_t)(s.inner * sin(rad));
        points[1].x = ui_round_x(s.cx + s.outer * cos(rad));
        points[1].y = s.cy + (int16_t)(s.outer * sin(rad));
        lv_line_set_points(needle, points, 2);
    }
}

// Animation callback for lower needle
static void lower_needle_anim_cb(void * var, int32_t v) {
    lv_obj_t* needle = (lv_obj_t*)var;
    if (needle != NULL) {
        int screen = 0;
        int gauge = 1; // bottom
        if (needle == ui_Lower_Needle) { screen = 0; gauge = 1; }
        else if (needle == ui_Lower_Needle2) { screen = 1; gauge = 1; }
        else if (needle == ui_Lower_Needle3) { screen = 2; gauge = 1; }
        else if (needle == ui_Lower_Needle4) { screen = 3; gauge = 1; }
        else if (needle == ui_Lower_Needle5) { screen = 4; gauge = 1; }

        NeedleStyle s = get_needle_style(screen, gauge);
        float rad = (v - 90) * PI / 180.0f;
        static lv_point_t points[2];
        points[0].x = ui_round_x(s.cx + s.inner * cos(rad));   // onto the squashed dial (see ui.h)
        points[0].y = s.cy + (int16_t)(s.inner * sin(rad));
        points[1].x = ui_round_x(s.cx + s.outer * cos(rad));
        points[1].y = s.cy + (int16_t)(s.outer * sin(rad));
        lv_line_set_points(needle, points, 2);
    }
}

// Auto-scroll timer handle (null when disabled)
static lv_timer_t *auto_scroll_timer = NULL;

// Set auto-scroll interval (seconds). 0 disables auto-scroll.
void set_auto_scroll_interval(uint16_t sec) {
    // Remove existing timer if present
    if (auto_scroll_timer) {
        lv_timer_del(auto_scroll_timer);
        auto_scroll_timer = NULL;
    }
    if (sec > 0) {
        // Create a timer that only advances screens when Settings is NOT active
        auto_scroll_timer = lv_timer_create([](lv_timer_t *t){ (void)t;
            // Do not auto-advance when the Settings screen is open
            if (lv_scr_act() == ui_Settings) return;
            ui_next_screen();
        }, (uint32_t)sec * 1000, NULL);
    }
}

// Smooth animated needle updates - now fast with line-based rendering!
void rotate_needle(int16_t angle) {
    if (ui_Needle != NULL && angle != current_needle_angle) {
        lv_anim_t a;
        lv_anim_init(&a);
        lv_anim_set_var(&a, ui_Needle);
        lv_anim_set_exec_cb(&a, needle_anim_cb);
        lv_anim_set_values(&a, current_needle_angle, angle);
        lv_anim_set_time(&a, 500);  // 500ms smooth animation
        lv_anim_set_path_cb(&a, lv_anim_path_linear);
        lv_anim_start(&a);
        current_needle_angle = angle;
    }
}

void rotate_lower_needle(int16_t angle) {
    if (ui_Lower_Needle != NULL && angle != current_lower_needle_angle) {
        lv_anim_t a;
        lv_anim_init(&a);
        lv_anim_set_var(&a, ui_Lower_Needle);
        lv_anim_set_exec_cb(&a, lower_needle_anim_cb);
        lv_anim_set_values(&a, current_lower_needle_angle, angle);
        lv_anim_set_time(&a, 500);  // 500ms smooth animation
        lv_anim_set_path_cb(&a, lv_anim_path_linear);
        lv_anim_start(&a);
        current_lower_needle_angle = angle;
    }
}

// Legacy unit-to-angle helpers removed; mapping now uses
// `gauge_value_to_angle_screen()` via `value_to_angle_for_param()`.

// Unified conversion function for all parameter types
// param_type: 0=RPM, 1=Coolant Temp, 2=Fuel, 3=Exhaust Temp, 4=Oil Pressure
// New version: per-screen, per-gauge calibration
int16_t value_to_angle_for_param(float value, int screen, int gauge) {
    int16_t angle = gauge_value_to_angle_screen(value, screen, gauge);
    return angle;
}

// Generic needle animation helper that caches the last angle per needle
static void animate_generic_needle(lv_obj_t* needle, int16_t &last_angle, int16_t new_angle, bool is_lower) {
    if (needle == NULL) {
        return;
    }
    if (new_angle == last_angle) {
        return;
    }

    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, needle);
    lv_anim_set_exec_cb(&a, is_lower ? lower_needle_anim_cb : needle_anim_cb);
    lv_anim_set_values(&a, last_angle, new_angle);
    lv_anim_set_time(&a, 500);
    lv_anim_set_path_cb(&a, lv_anim_path_linear);
    lv_anim_start(&a);

    

    last_angle = new_angle;
}

// Initialize all needle positions to defaults: top needles at 0°, bottom needles at 180°
void initialize_needle_positions() {
    // Set all top needles to 0 degrees (pointing up)
    // Initialize line-based needles by calling the same callbacks used by animations
    if (ui_Needle) needle_anim_cb(ui_Needle, 0);
    if (ui_Needle2) needle_anim_cb(ui_Needle2, 0);
    if (ui_Needle3) needle_anim_cb(ui_Needle3, 0);
    if (ui_Needle4) needle_anim_cb(ui_Needle4, 0);
    if (ui_Needle5) needle_anim_cb(ui_Needle5, 0);

    // Set all bottom needles to 180 degrees (pointing down)
    if (ui_Lower_Needle) lower_needle_anim_cb(ui_Lower_Needle, 180);
    if (ui_Lower_Needle2) lower_needle_anim_cb(ui_Lower_Needle2, 180);
    if (ui_Lower_Needle3) lower_needle_anim_cb(ui_Lower_Needle3, 180);
    if (ui_Lower_Needle4) lower_needle_anim_cb(ui_Lower_Needle4, 180);
    if (ui_Lower_Needle5) lower_needle_anim_cb(ui_Lower_Needle5, 180);
}

// File-level tracking for number displays (moved out of function scope for external reset)
static bool number_displays_created[5] = {false, false, false, false, false};
static float last_display_values[5] = {NAN, NAN, NAN, NAN, NAN};
static String last_display_units[5] = {"", "", "", "", ""};
static String last_display_descriptions[5] = {"", "", "", "", ""};


// Angle fields are shown with "°" in the value, and no separate unit:
// directions (heading, course, bearing...) with at least 3 digits ("045°",
// "045.3°"), other angles as "2.5°". Rate of turn isn't one of these: it's
// a number with "°/min" in the label row (convert_unit does that).
// deg: the value after convert_unit (degrees; °/s for a rate). si_unit: the
// field's unit before conversion. decimals: the setting, -1 = automatic.
// False if the field isn't an angle.
static bool angle_value_text(const String& path, const String& si_unit, float deg, int decimals,
                             const char* desc, char* buf, size_t n) {
    int kind = data_field_angle_kind(path, si_unit);
    if (kind == DATA_ANGLE_NONE || kind == DATA_ANGLE_RATE) return false;
    if (isnan(deg)) { snprintf(buf, n, "--"); return true; }
    if (kind == DATA_ANGLE_BEARING) {
        int dp = decimals < 0 ? 0 : decimals;
        float d = fmodf(deg, 360.0f);
        if (d < 0) d += 360.0f;
        if (d >= 360.0f - 0.5f * powf(10.0f, (float)-dp)) d = 0.0f;     // would round to 360
        snprintf(buf, n, "%0*.*f\xC2\xB0", dp ? 4 + dp : 3, dp, d);
    } else {
        snprintf(buf, n, "%.*f\xC2\xB0", decimals < 0 ? get_display_decimals(desc) : decimals, deg);
    }
    return true;
}

// A value with the Set Level offset taken off, if it's the pitch or roll
// field the offset was set from (deg: after convert_unit, in degrees), so
// data fields agree with the attitude indicators
static float level_adjust(const String& path, float deg) {
    return isnan(deg) ? deg : deg - attitude_level_offset_for(path.c_str());
}

// The SI unit a field's value is stored in (inferred from a custom path if
// no metadata has arrived)
static String field_si_unit(const String& path) {
    String u = get_sensor_unit_by_path(path);
    return u.length() ? u : infer_unit_from_path(path);
}

// Text value for a path (e.g. the time, or an angle with "°"), and the
// description to show with it (a custom label wins). Text values have no
// units and no alarms.
static bool path_text(int screen_idx, int slot, const String& path, String& text, String& desc) {
    String tdesc;
    if (path.length() == 0) return false;
    {   // Angles
        String si = field_si_unit(path);
        int kind = data_field_angle_kind(path, si);
        if (kind != DATA_ANGLE_NONE && kind != DATA_ANGLE_RATE) {
            float v = get_sensor_value_by_path(path);
            String u = si;
            if (!isnan(v)) v = level_adjust(path, convert_unit(v, u, path, u));
            desc = get_sensor_description_by_path(path);
            { const char* cl = get_custom_label(screen_idx, slot); if (cl[0]) desc = String(cl); }
            char b[24];
            angle_value_text(path, si, v, screen_value_decimals(&screen_configs[screen_idx], slot),
                             desc.c_str(), b, sizeof(b));
            text = b;
            return true;
        }
    }
    if (wind_angle_text(path, text)) {        // e.g. "45° P", like the Wind screen
        desc = get_sensor_description_by_path(path);
        { const char* cl = get_custom_label(screen_idx, slot); if (cl[0]) desc = String(cl); }
        return true;
    }
    if (!get_sensor_text_by_path(path, text, tdesc)) return false;
    desc = tdesc.length() ? tdesc : get_sensor_description_by_path(path);
    { const char* cl = get_custom_label(screen_idx, slot); if (cl[0]) desc = String(cl); }
    return true;
}

// A field's value as text, with its display unit and description (the label
// override for `slot` wins). Angles: "045°" etc. and no unit. Other values:
// the slot's decimals setting, else the field's usual. max_age_ms: older
// data shows as "--"; 0 = the last value, however old. "" / "0" = None.
static void field_display(int screen_idx, int slot, const String& path, uint32_t max_age_ms,
                          char* buf, size_t n, String& unit, String& desc) {
    unit = ""; desc = "";
    if (path.length() == 0 || path == "0") { snprintf(buf, n, "--"); return; }
    String txt, tdesc;
    if (max_age_ms == 0 && path_text(screen_idx, slot, path, txt, tdesc)) {
        snprintf(buf, n, "%s", txt.c_str()); desc = tdesc; return;
    }
    float v = max_age_ms ? get_fresh_value_by_path(path, max_age_ms) : get_sensor_value_by_path(path);
    String si = field_si_unit(path);
    unit = si;
    if (!isnan(v)) v = level_adjust(path, convert_unit(v, unit, path, unit));
    desc = get_sensor_description_by_path(path);
    { const char* cl = get_custom_label(screen_idx, slot); if (cl[0]) desc = String(cl); }
    int dp = screen_value_decimals(&screen_configs[screen_idx], slot);
    if (angle_value_text(path, si, v, dp, desc.c_str(), buf, n)) { unit = ""; return; }
    format_value_text(buf, n, v, unit.c_str(), desc.c_str(), dp);
}

// Reset tracking for number display (called when display is externally recreated)
extern "C" void reset_number_display_tracking(int screen_num) {
    if (screen_num < 1 || screen_num > 5) return;
    int screen_idx = screen_num - 1;
    
    // Reset tracking for this screen to force update on next cycle
    number_displays_created[screen_idx] = true;  // Mark as created externally
    last_display_values[screen_idx] = NAN;
    last_display_units[screen_idx] = "";
    last_display_descriptions[screen_idx] = "";
}

// Force immediate update of number display (bypasses change detection)
extern "C" void force_update_number_display(int screen_num) {
    if (screen_num < 1 || screen_num > 5) return;
    int screen_idx = screen_num - 1;
    
    // Get the configured Signal K path
    String number_path = String(screen_configs[screen_idx].number_path);
    if (number_path.length() == 0) {
        number_display_update(screen_idx, NAN, "No Path", "");
        return;
    }

    {   // Text value (e.g. "motoring", the time): shown as-is
        String txt, tdesc;
        if (path_text(screen_idx, 0, number_path, txt, tdesc)) {
            if (!number_displays_created[screen_idx]) {
                number_display_create(screen_idx);
                number_displays_created[screen_idx] = true;
            }
            number_display_update_text(screen_idx, txt.c_str(), "", tdesc.c_str());
            last_display_values[screen_idx] = NAN;
            last_display_units[screen_idx] = "";
            last_display_descriptions[screen_idx] = "";
            return;
        }
    }
    
    // Get current sensor data
    float display_value = get_sensor_value_by_path(number_path);
    String unit_str = get_sensor_unit_by_path(number_path);
    String description = get_sensor_description_by_path(number_path);
    { const char* cl = get_custom_label(screen_idx, 0); if (cl[0]) description = String(cl); }
    
    // Convert SI units to display units based on unit system preference
    display_value = convert_unit(display_value, unit_str, number_path, unit_str);
    
    // Force update regardless of change detection
    if (!isnan(display_value)) {
        number_display_update(screen_idx, display_value, unit_str.c_str(), description.c_str());
    } else {
        number_display_update(screen_idx, NAN, unit_str.c_str(), description.c_str());
    }
    
    // Update tracking with current values
    last_display_values[screen_idx] = display_value;
    last_display_units[screen_idx] = unit_str;
    last_display_descriptions[screen_idx] = description;
}

// Update number display for the active screen using live Signal K sensor values
static void update_number_display_for_screen(int screen_num) {
    if (screen_num < 1 || screen_num > 5) return;
    
    int screen_idx = screen_num - 1;  // Convert to 0-based index
    
    // Get the configured Signal K path for this screen's number display
    String number_path = String(screen_configs[screen_idx].number_path);
    if (number_path.length() == 0) {
        // No path configured, show placeholder
        if (!number_displays_created[screen_idx]) {
            number_display_create(screen_idx);
            number_displays_created[screen_idx] = true;
        }
        number_display_update(screen_idx, NAN, "No Path", "");
        return;
    }

    {   // Text value (e.g. "motoring", the time): shown as-is
        String txt, tdesc;
        if (path_text(screen_idx, 0, number_path, txt, tdesc)) {
            if (!number_displays_created[screen_idx]) {
                number_display_create(screen_idx);
                number_displays_created[screen_idx] = true;
            }
            number_display_update_text(screen_idx, txt.c_str(), "", tdesc.c_str());
            last_display_values[screen_idx] = NAN;
            last_display_units[screen_idx] = "";
            last_display_descriptions[screen_idx] = "";
            return;
        }
    }
    
    // Find the sensor index for this path
    int sensor_idx = -1;
    for (int i = 0; i < NUM_SCREENS * 2; i++) {
        if (get_signalk_path_by_index(i) == number_path) {
            sensor_idx = i;
            break;
        }
    }
    
    float display_value = 0.0f;
    String unit_str = "";
    String description = "";
    
    if (sensor_idx >= 0) {
        // Use the sensor value from the matching path
        display_value = get_sensor_value(sensor_idx);
        
        // Get metadata from SignalK (units and description)
        unit_str = get_sensor_unit(sensor_idx);
        description = get_sensor_description(sensor_idx);
        
        // Convert SI units to display units based on unit system preference
        display_value = convert_unit(display_value, unit_str, number_path, unit_str);
    } else {
        // Path is not a gauge path — look it up via extended sensor maps
        display_value = get_sensor_value_by_path(number_path);
        unit_str = get_sensor_unit_by_path(number_path);
        description = get_sensor_description_by_path(number_path);
        display_value = convert_unit(display_value, unit_str, number_path, unit_str);
    }

    // Apply custom label override if set
    { const char* cl = get_custom_label(screen_idx, 0); if (cl[0]) description = String(cl); }
    // Create number display if it doesn't exist (note: may also be created externally via ui_hotupdate)
    if (!number_displays_created[screen_idx]) {
        number_display_create(screen_idx);
        number_displays_created[screen_idx] = true;
        // Reset tracking to force immediate update
        last_display_values[screen_idx] = NAN;
        last_display_units[screen_idx] = "";
        last_display_descriptions[screen_idx] = "";
    }
    
    // Only update display if value, unit, or description changed
    bool value_changed = (isnan(display_value) != isnan(last_display_values[screen_idx])) ||
                         (!isnan(display_value) && fabs(display_value - last_display_values[screen_idx]) > 0.001f);
    bool unit_changed = (unit_str != last_display_units[screen_idx]);
    bool desc_changed = (description != last_display_descriptions[screen_idx]);
    
    if (value_changed || unit_changed || desc_changed) {
        // Update the display with separate unit and description
        if (!isnan(display_value)) {
            number_display_update(screen_idx, display_value, unit_str.c_str(), description.c_str());
        } else {
            number_display_update(screen_idx, NAN, unit_str.c_str(), description.c_str());
        }
        
        // Save current state
        last_display_values[screen_idx] = display_value;
        last_display_units[screen_idx] = unit_str;
        last_display_descriptions[screen_idx] = description;
        last_display_values[screen_idx] = display_value;
        last_display_units[screen_idx] = unit_str;
    }
    
    // Buzzer alarm check for Number display
    // Low alarm: threshold in min[0][1], enable flag in buzzer[0][1]
    // High alarm: threshold in max[0][2], enable flag in buzzer[0][2]
    if (!isnan(display_value) && buzzer_mode != 0) {
        extern uint16_t buzzer_cooldown_sec;
        unsigned long ALERT_COOLDOWN_MS = (buzzer_cooldown_sec == 0) ? 0UL : (unsigned long)buzzer_cooldown_sec * 1000UL;
        unsigned long now_buz = millis();
        bool cooldown_ok = (now_buz - last_buzzer_time > ALERT_COOLDOWN_MS);
        bool low_armed  = (screen_configs[screen_idx].buzzer[0][1] != 0);
        bool high_armed = (screen_configs[screen_idx].buzzer[0][2] != 0);
        float low_thresh  = screen_configs[screen_idx].min[0][1];
        float high_thresh = screen_configs[screen_idx].max[0][2];
        bool low_fired  = low_armed  && (display_value < low_thresh);
        bool high_fired = high_armed && (display_value > high_thresh);
        if ((low_fired || high_fired) && (first_run_buzzer || cooldown_ok)) {
            if (now_buz - last_alarm_log_time > ALARM_LOG_INTERVAL_MS) {
                Serial.printf("[ALARM] screen=%d number=%.2f low=%s(%.2f) high=%s(%.2f)\n",
                    screen_idx, display_value,
                    low_fired  ? "TRIP" : "ok", low_thresh,
                    high_fired ? "TRIP" : "ok", high_thresh);
                last_alarm_log_time = now_buz;
            }
            trigger_buzzer_alert();
            last_buzzer_time = now_buz;
            first_run_buzzer = false;
        }
    }
}

// Update dual number displays for the active screen using live Signal K sensor values
static void update_dual_number_display_for_screen(int screen_num) {
    if (screen_num < 1 || screen_num > 5) return;
    
    int screen_idx = screen_num - 1;  // Convert to 0-based index
    
    // Get the configured Signal K paths for top and bottom displays
    String top_path = String(screen_configs[screen_idx].dual_top_path);
    String bottom_path = String(screen_configs[screen_idx].dual_bottom_path);
    
    // Note: Dual display creation now happens only in apply_all_screen_visuals() at boot
    // This ensures displays are only created for screens configured as DUAL type
    
    // Helper lambda to get value and metadata for a path
    auto get_path_data = [](const String& path, float& value, String& unit, String& description) {
        if (path.length() == 0) {
            value = NAN;
            unit = "No Path";
            description = "";
            return false;
        }
        
        // Get data directly by path (works for gauge, number, and dual display paths)
        value = get_sensor_value_by_path(path);
        unit = get_sensor_unit_by_path(path);
        description = get_sensor_description_by_path(path);
        
        if (isnan(value)) {
            unit = "";
            description = "";
            return false;
        }
        
        value = convert_unit(value, unit, path, unit);
        return true;
    };
    
    // Get top display data
    float top_value = 0.0f;
    String top_unit = "";
    String top_description = "";
    get_path_data(top_path, top_value, top_unit, top_description);
    { const char* cl = get_custom_label(screen_idx, 0); if (cl[0]) top_description = String(cl); }
    
    // Get bottom display data
    float bottom_value = 0.0f;
    String bottom_unit = "";
    String bottom_description = "";
    get_path_data(bottom_path, bottom_value, bottom_unit, bottom_description);
    { const char* cl = get_custom_label(screen_idx, 1); if (cl[0]) bottom_description = String(cl); }
    
    // Update both displays
    {   // Text values (e.g. "motoring", the time) are shown as-is; missing numbers as "--"
        String txt, tdesc;
        if (path_text(screen_idx, 0, top_path, txt, tdesc))
            dual_number_display_update_top_text(screen_idx, txt.c_str(), "", tdesc.c_str());
        else
            dual_number_display_update_top(screen_idx, top_value, top_unit.c_str(), top_description.c_str());
        if (path_text(screen_idx, 1, bottom_path, txt, tdesc))
            dual_number_display_update_bottom_text(screen_idx, txt.c_str(), "", tdesc.c_str());
        else
            dual_number_display_update_bottom(screen_idx, bottom_value, bottom_unit.c_str(), bottom_description.c_str());
    }

    // Buzzer alarm check for Dual display
    // Top:    min/max/buzzer[0][1] = low,  [0][2] = high
    // Bottom: min/max/buzzer[1][1] = low,  [1][2] = high
    if (buzzer_mode != 0) {
        extern uint16_t buzzer_cooldown_sec;
        unsigned long ALERT_COOLDOWN_MS = (buzzer_cooldown_sec == 0) ? 0UL : (unsigned long)buzzer_cooldown_sec * 1000UL;
        unsigned long now_buz = millis();
        bool cooldown_ok = (now_buz - last_buzzer_time > ALERT_COOLDOWN_MS);
        float dual_vals[2] = { top_value, bottom_value };
        for (int ch = 0; ch < 2; ch++) {
            if (isnan(dual_vals[ch])) continue;
            bool la = (screen_configs[screen_idx].buzzer[ch][1] != 0);
            bool ha = (screen_configs[screen_idx].buzzer[ch][2] != 0);
            bool lf = la && (dual_vals[ch] < screen_configs[screen_idx].min[ch][1]);
            bool hf = ha && (dual_vals[ch] > screen_configs[screen_idx].max[ch][2]);
            if ((lf || hf) && (first_run_buzzer || cooldown_ok)) {
                if (now_buz - last_alarm_log_time > ALARM_LOG_INTERVAL_MS) {
                    Serial.printf("[ALARM DUAL] screen=%d ch=%d val=%.2f low=%s(%.2f) high=%s(%.2f)\n",
                        screen_idx, ch, dual_vals[ch],
                        lf ? "TRIP" : "ok", screen_configs[screen_idx].min[ch][1],
                        hf ? "TRIP" : "ok", screen_configs[screen_idx].max[ch][2]);
                    last_alarm_log_time = now_buz;
                }
                trigger_buzzer_alert();
                last_buzzer_time = now_buz;
                first_run_buzzer = false;
                break; // one beep per update cycle
            }
        }
    }
}

// Update a Quad / Hex / Octo value screen (screen_num 1-5) from live values
static void update_multi_value_display_for_screen(int screen_num) {
    if (screen_num < 1 || screen_num > 5) return;
    int screen_idx = screen_num - 1;  // Convert to 0-based index
    ScreenConfig* cfg = &screen_configs[screen_idx];
    int count = multi_value_count(cfg->display_type);

    float vals[MULTI_MAX_SLOTS];
    for (int k = 0; k < count; k++) {
        String path = String(multi_slot_path(cfg, k));
        float value = NAN;
        String unit, description;
        if (path.length() > 0) {
            value = get_sensor_value_by_path(path);
            if (!isnan(value)) {
                unit = get_sensor_unit_by_path(path);
                description = get_sensor_description_by_path(path);
                value = convert_unit(value, unit, path, unit);
            }
        }
        vals[k] = value;
        // Text values (e.g. "motoring", the time) are shown as-is; missing numbers as "--"
        String txt, tdesc;
        if (path_text(screen_idx, k, path, txt, tdesc)) {
            multi_value_display_update_text(screen_idx, k, txt.c_str(), "", tdesc.c_str());
        } else {
            const char* cl = get_custom_label(screen_idx, k);
            if (cl[0]) description = String(cl);
            multi_value_display_update(screen_idx, k, value, unit.c_str(), description.c_str());
        }
    }

    // Buzzer alarms (thresholds: see multi_slot_low/high in screen_config_c_api.h)
    if (buzzer_mode != 0) {
        extern uint16_t buzzer_cooldown_sec;
        unsigned long ALERT_COOLDOWN_MS = (buzzer_cooldown_sec == 0) ? 0UL : (unsigned long)buzzer_cooldown_sec * 1000UL;
        unsigned long now_buz = millis();
        bool cooldown_ok = (now_buz - last_buzzer_time > ALERT_COOLDOWN_MS);
        bool fired = false;
        for (int k = 0; k < count && !fired; k++) {
            if (isnan(vals[k])) continue;
            bool lf = multi_slot_low_buz(cfg, k)  && vals[k] < multi_slot_low(cfg, k);
            bool hf = multi_slot_high_buz(cfg, k) && vals[k] > multi_slot_high(cfg, k);
            if ((lf || hf) && (first_run_buzzer || cooldown_ok)) fired = true;
        }
        if (fired) {
            if (now_buz - last_alarm_log_time > ALARM_LOG_INTERVAL_MS) {
                Serial.printf("[ALARM VALUES] screen=%d fired\n", screen_idx);
                last_alarm_log_time = now_buz;
            }
            trigger_buzzer_alert();
            last_buzzer_time = now_buz;
            first_run_buzzer = false;
        }
    }
}

// Update a Navigation screen (0-based index) from live values. A value older
// than NAV_STALE_MS (nav_display.h) shows as no data.
//
// Called every 100 ms, but a field is only read and redrawn when its data has
// arrived again since the last call, or has just gone stale: one lookup per
// field otherwise. (The display objects also skip changes too small to see.)
static void update_nav_display_for_screen(int screen_idx) {
    ScreenConfig* cfg = &screen_configs[screen_idx];

    // When each field's data last arrived, as of the last update; slots
    // NAV_FIELD_COUNT and +1 are pitch and roll
    struct Seen { uint32_t build; uint32_t rx[NAV_FIELD_COUNT + 2]; bool fresh[NAV_FIELD_COUNT + 2]; };
    static Seen seen[NUM_SCREENS];
    Seen& sn = seen[screen_idx];
    const uint32_t build = nav_display_build_id(screen_idx);
    const bool force = sn.build != build;           // rebuilt: send everything
    sn.build = build;
    const uint32_t now = millis();
    // True if path's data is new or has just gone stale (and records that)
    auto changed = [&](int slot, const char* path) -> bool {
        if (!path[0] || strcmp(path, "0") == 0) return force;
        uint32_t rx = get_sensor_rx_ms_by_path(String(path));
        // Signed: data can arrive (on core 0) after `now` was read
        bool fresh = rx != 0 && (int32_t)(now - rx) <= (int32_t)NAV_STALE_MS;
        if (!force && rx == sn.rx[slot] && fresh == sn.fresh[slot]) return false;
        sn.rx[slot] = rx;
        sn.fresh[slot] = fresh;
        return true;
    };

    // Attitude: the screen's chosen pitch / roll sources, less the Set Level
    // offsets (shared with the Attitude screen)
    bool att_new = changed(NAV_FIELD_COUNT, cfg->nav_att_path[0]);
    att_new = changed(NAV_FIELD_COUNT + 1, cfg->nav_att_path[1]) || att_new;
    if (att_new) {
        float pitch, roll;
        int att_ok = nav_read_attitude(screen_idx, &pitch, &roll);
        // Less the Set Level offsets, if they were set from these sources
        float lvl_p = attitude_level_offset_for(cfg->nav_att_path[0]);
        float lvl_r = attitude_level_offset_for(cfg->nav_att_path[1]);
        nav_display_set_attitude(screen_idx, isnan(pitch) ? 0.0f : pitch - lvl_p,
                                 isnan(roll) ? 0.0f : roll - lvl_r, att_ok);
    }

    for (int k = 0; k < NAV_FIELD_COUNT; k++) {
        if (!changed(k, nav_field_path(cfg, k))) continue;
        String path = String(nav_field_path(cfg, k));
        path.trim();
        if (path == "0") path = "";                 // "None" in the settings
        float value = NAN;
        String unit, desc, si;
        if (path.length() > 0) {
            value = get_fresh_value_by_path(path, NAV_STALE_MS);
            si = field_si_unit(path);
            unit = si;
            desc = get_sensor_description_by_path(path);
            if (!isnan(value)) value = level_adjust(path, convert_unit(value, unit, path, unit));
            else convert_unit(0.0f, si, path, unit);         // the display unit, for the label row
        }
        const char* cl = get_custom_label(screen_idx, k);
        if (cl[0]) desc = String(cl);
        // Angles: "045°" etc., no separate unit
        char abuf[24];
        bool is_angle = path.length() > 0 &&
            angle_value_text(path, si, value, screen_value_decimals(cfg, k), desc.c_str(), abuf, sizeof(abuf));
        if (is_angle) unit = "";
        // "Show +/- prefix": "+" before positive numbers (text values, e.g.
        // the time, are left alone below)
        const bool plus = nav_field_plus_sign(cfg, k);
        if (is_angle && plus) value_add_plus_sign(abuf, sizeof(abuf));

        switch (k) {
            case NAV_LEFT_TAPE:
            case NAV_RIGHT_TAPE: {
                int side = (k == NAV_LEFT_TAPE) ? 0 : 1;
                // With the prefix, format here what the tape would have
                // formatted itself, and pass it as the text
                char tbuf[24];
                const char* ttxt = is_angle ? abuf : nullptr;
                if (!is_angle && plus) {
                    format_value_text(tbuf, sizeof(tbuf), value, unit.c_str(), desc.c_str(),
                                      screen_value_decimals(cfg, k));
                    value_add_plus_sign(tbuf, sizeof(tbuf));
                    ttxt = tbuf;
                }
                nav_display_set_tape(screen_idx, side, value, cfg->nav_range[side], unit.c_str(), desc.c_str(),
                                     ttxt);
                break;
            }
            case NAV_HEADING:
                nav_display_set_heading(screen_idx, value, desc.c_str());
                break;
            default: {
                if (is_angle) {
                    nav_display_set_field(screen_idx, k, abuf, "", desc.c_str());
                    break;
                }
                // Text values (e.g. the time) are shown as they are
                String txt, tdesc;
                if (path_text(screen_idx, k, path, txt, tdesc)) {
                    nav_display_set_field(screen_idx, k, txt.c_str(), "", tdesc.c_str());
                    break;
                }
                char buf[32];
                format_value_text(buf, sizeof(buf), value, unit.c_str(), desc.c_str(),
                                  screen_value_decimals(cfg, k));
                if (plus) value_add_plus_sign(buf, sizeof(buf));
                nav_display_set_field(screen_idx, k, buf, unit.c_str(), desc.c_str());
                break;
            }
        }
    }

    // Ground grid that moves: speed over ground, else through the water
    // (both m/s); heading (degrees as received), else course over ground.
    // nav_display uses the heading tape's own heading when it has one.
    if ((cfg->nav_grid & (NAV_GRID_ON | NAV_GRID_MOVE)) == (NAV_GRID_ON | NAV_GRID_MOVE)) {
        static const String SOG = String((int)N2K_SOG), STW = String((int)N2K_SPEED_WATER);
        static const String HDG = String((int)N2K_HEADING), COG = String((int)N2K_COG);
        float spd = get_fresh_value_by_path(SOG, NAV_STALE_MS);
        if (isnan(spd)) spd = get_fresh_value_by_path(STW, NAV_STALE_MS);
        float hdg = get_fresh_value_by_path(HDG, NAV_STALE_MS);
        if (isnan(hdg)) hdg = get_fresh_value_by_path(COG, NAV_STALE_MS);
        nav_display_set_motion(screen_idx, spd, hdg);
    }
}

// Update gauge+number display for the active screen using live Signal K sensor values
static void update_gauge_number_display_for_screen(int screen_num) {
    if (screen_num < 1 || screen_num > 5) return;
    
    int screen_idx = screen_num - 1;  // Convert to 0-based index
    
    // Get the configured Signal K path for the center number display
    String center_path = String(screen_configs[screen_idx].gauge_num_center_path);
    
    // Note: Gauge+Number display creation now happens only in apply_all_screen_visuals() at boot
    // This ensures displays are only created for screens configured as GAUGE_NUMBER type
    
    // Helper lambda to get value and metadata for a path
    auto get_path_data = [](const String& path, float& value, String& unit, String& description) {
        if (path.length() == 0) {
            value = NAN;
            unit = "No Path";
            description = "";
            return false;
        }
        
        // Get data directly by path
        value = get_sensor_value_by_path(path);
        unit = get_sensor_unit_by_path(path);
        description = get_sensor_description_by_path(path);
        
        if (isnan(value)) {
            unit = "";
            description = "";
            return false;
        }
        
        value = convert_unit(value, unit, path, unit);
        return true;
    };
    
    // Get center display data
    float center_value = 0.0f;
    String center_unit = "";
    String center_description = "";
    get_path_data(center_path, center_value, center_unit, center_description);
    { const char* cl = get_custom_label(screen_idx, 0); if (cl[0]) center_description = String(cl); }
    
    // Update center number display
    {   // Text values (e.g. "motoring", angles with °) are shown as-is; missing numbers as "--"
        String txt, tdesc;
        if (path_text(screen_idx, 0, center_path, txt, tdesc)) {
            tdesc = get_sensor_description_by_path(center_path);   // shown as an abbreviation here
            { const char* cl = get_custom_label(screen_idx, 0); if (cl[0]) tdesc = String(cl); }
            gauge_number_display_update_center_text(screen_idx, txt.c_str(), "", tdesc.c_str());
        } else {
            gauge_number_display_update_center(screen_idx, center_value, center_unit.c_str(), center_description.c_str());
        }
    }

    // Buzzer alarm check for Gauge+Number center display
    // min[1][1]/buzzer[1][1]=low, max[1][2]/buzzer[1][2]=high
    if (!isnan(center_value) && buzzer_mode != 0) {
        extern uint16_t buzzer_cooldown_sec;
        unsigned long ALERT_COOLDOWN_MS = (buzzer_cooldown_sec == 0) ? 0UL : (unsigned long)buzzer_cooldown_sec * 1000UL;
        unsigned long now_buz = millis();
        bool cooldown_ok = (now_buz - last_buzzer_time > ALERT_COOLDOWN_MS);
        bool la = (screen_configs[screen_idx].buzzer[1][1] != 0);
        bool ha = (screen_configs[screen_idx].buzzer[1][2] != 0);
        bool lf = la && (center_value < screen_configs[screen_idx].min[1][1]);
        bool hf = ha && (center_value > screen_configs[screen_idx].max[1][2]);
        if ((lf || hf) && (first_run_buzzer || cooldown_ok)) {
            if (now_buz - last_alarm_log_time > ALARM_LOG_INTERVAL_MS) {
                Serial.printf("[ALARM GNUM] screen=%d center=%.2f low=%s(%.2f) high=%s(%.2f)\n",
                    screen_idx, center_value,
                    lf ? "TRIP" : "ok", screen_configs[screen_idx].min[1][1],
                    hf ? "TRIP" : "ok", screen_configs[screen_idx].max[1][2]);
                last_alarm_log_time = now_buz;
            }
            trigger_buzzer_alert();
            last_buzzer_time = now_buz;
            first_run_buzzer = false;
        }
    }
}

static void update_graph_display_for_screen(int screen_num) {
    if (screen_num < 1 || screen_num > 5) return;
    
    const int s = screen_num - 1;

    // Series 1 is number_path, series 2 graph_path_2 ("" / "0" = None). Each
    // is value slot k: its label override and Decimals setting.
    const char* paths[2] = {screen_configs[s].number_path, screen_configs[s].graph_path_2};
    char txt[2][24];
    String unit[2], desc[2];
    GraphSeries gs[2];
    const GraphSeries* in[2] = {NULL, NULL};
    for (int k = 0; k < 2; k++) {
        String path = paths[k];
        if (path.length() == 0 || path == "0") continue;
        // As the value screens show it ("6.4", "045°"), and the number to graph
        field_display(s, k, path, 0, txt[k], sizeof(txt[k]), unit[k], desc[k]);
        float v = get_sensor_value_by_path(path);
        if (!isnan(v)) {
            String u = field_si_unit(path);
            v = level_adjust(path, convert_unit(v, u, path, u));
        }
        gs[k].value = v;
        gs[k].text = txt[k];
        gs[k].unit = unit[k].c_str();
        gs[k].label = desc[k].c_str();
        in[k] = &gs[k];
    }
    graph_display_update(s, in[0], in[1]);
}

// Dial screens: dial u (0 = the only / left one, 1 = right) is dial_path(),
// value slot u (its label and decimals). Data older than 5 s shows as none;
// the needle stays where it was.
static float dial_value(int s, int u) {
    String path = dial_path(&screen_configs[s], u);
    if (path.length() == 0 || path == "0") return NAN;
    float v = get_fresh_value_by_path(path, NAV_STALE_MS);
    if (!isnan(v)) {
        String u = field_si_unit(path);
        v = level_adjust(path, convert_unit(v, u, path, u));
    }
    return v;
}

static void update_dial_display_for_screen(int s) {
    for (int u = 0; u < dial_count(screen_configs[s].display_type); u++) {
    String path = dial_path(&screen_configs[s], u);
    char txt[24];
    String unit, desc;
    field_display(s, u, path, NAV_STALE_MS, txt, sizeof(txt), unit, desc);
    if (path.length() == 0 || path == "0") desc = "";
    const float v = dial_value(s, u);
    dial_display_update(s, u, v, txt, unit.c_str(), desc.c_str());

    // Buzzer while the value is in a sector with its buzzer on (Global mode
    // also checks the screens not shown, in the loop)
    const int sec = dial_alarm_sector(dial_cfg(&screen_configs[s], u), v);
    if (sec >= 0 && buzzer_mode != 0) {
        extern uint16_t buzzer_cooldown_sec;
        const unsigned long cooldown_ms = (unsigned long)buzzer_cooldown_sec * 1000UL;
        const unsigned long now = millis();
        if (first_run_buzzer || now - last_buzzer_time > cooldown_ms) {
            if (now - last_alarm_log_time > ALARM_LOG_INTERVAL_MS) {
                Serial.printf("[ALARM] screen=%d dial %d=%.2f in sector %d\n", s, u + 1, v, sec + 1);
                last_alarm_log_time = now;
            }
            trigger_buzzer_alert();
            last_buzzer_time = now;
            first_run_buzzer = false;
        }
    }
    }
}

// Update both needles for the active screen using live Signal K sensor values
// ── Data sources of the Wind, AIS, Position, Anchor and Attitude screens ──
// (see screen_sources.h)

// Slot k's value in SI units, angles in degrees (a field in radians is
// converted). max_age_ms: NAN if older; 0 = the last value, however old.
static float src_value(int s, int k, uint32_t max_age_ms, bool angle) {
    String p = screen_src_path(s, k);
    if (p.length() == 0) return NAN;                // None
    float v = max_age_ms ? get_fresh_value_by_path(p, max_age_ms) : get_sensor_value_by_path(p);
    if (angle && !isnan(v)) {
        String u = get_sensor_unit_by_path(p);
        if (u.length() == 0) u = infer_unit_from_path(p);
        if (u == "rad") v *= 57.2957795f;
    }
    return v;
}

// Latitude / longitude: by default the boat position from PGN 129025 / 129029
static float src_lat(int s, int k) { return screen_src_is_default(s, k) ? (float)g_nav_latitude  : src_value(s, k, 0, false); }
static float src_lon(int s, int k) { return screen_src_is_default(s, k) ? (float)g_nav_longitude : src_value(s, k, 0, false); }

// When the latest latitude + longitude arrived (millis, 0 = never): the older of the two
static uint32_t src_pos_ms(int s, int klat, int klon) {
    auto rx = [s](int k) {
        return screen_src_is_default(s, k) ? (uint32_t)g_nav_pos_ms : get_sensor_rx_ms_by_path(screen_src_path(s, k));
    };
    const uint32_t a = rx(klat), o = rx(klon);
    if (a == 0 || o == 0) return 0;
    return (int32_t)(a - o) < 0 ? a : o;
}

// Anchor alarm: checked for every anchor screen, whichever screen is up and
// also while the settings page is open (the display pauses then, the alarm
// doesn't). Turns the backlight on if it has timed out, and keeps it on: the
// banner is the only warning, as this board has no buzzer.
static void anchor_alarm_loop() {
    static uint32_t last_ms = 0;
    if (millis() - last_ms < 100) return;
    last_ms = millis();
    anchor_alarm_begin();
    for (int s = 0; s < NUM_SCREENS; s++) {
        if (screen_configs[s].display_type != DISPLAY_TYPE_ANCHOR) continue;
        // The time first: a fix arriving in between is then just seen again next time
        const uint32_t pos_ms = src_pos_ms(s, OWN_SRC_LAT, OWN_SRC_LON);
        anchor_alarm_check(s, src_lat(s, OWN_SRC_LAT), src_lon(s, OWN_SRC_LON), pos_ms);
    }
    anchor_alarm_banner_update();
    if (anchor_alarm_active()) {
        g_last_activity_ms = millis();
        if (g_screen_is_off) {
            g_screen_is_off = false;
            Set_Backlight(LCD_Backlight);
            Serial.println("[SCREEN] Screen on: anchor alarm");
        }
    }
}

// Whether slot k's heading is true (not magnetic)
static int src_heading_true(int s, int k) {
    String p = screen_src_path(s, k);
    uint16_t id = data_field_id_from_stored(p);
    if (id == N2K_HEADING) return g_n2k_heading_true;
    if (id >= N0183_FIELD_FIRST) return n0183_is_true_heading(id) ? 1 : 0;
    return p.indexOf("True") >= 0 ? 1 : 0;            // custom path
}

extern "C" void update_needles_for_screen(int screen_num) {
    // Index 1-5 correspond to Screen1..Screen5
    if (screen_num < 1 || screen_num > 5) return;
    
    // Check display type for this screen (0-based index)
    int screen_idx = screen_num - 1;
    if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_NUMBER) {
        // Number display mode - show single large number
        update_number_display_for_screen(screen_num);
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_DUAL) {
        // Dual display mode - show two numbers (top and bottom)
        update_dual_number_display_for_screen(screen_num);
        return;
    } else if (multi_value_count(screen_configs[screen_idx].display_type) > 0) {
        // Quad / Hex / Octo: 4, 6 or 8 values
        update_multi_value_display_for_screen(screen_num);
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_NONE) {
        return;   // screen switched off
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_NAV) {
        update_nav_display_for_screen(screen_idx);
        return;
    } else if (IS_DIAL_TYPE(screen_configs[screen_idx].display_type)) {
        update_dial_display_for_screen(screen_idx);
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_GAUGE_NUMBER) {
        // Gauge+Number display mode - show gauge on top, number in center
        update_gauge_number_display_for_screen(screen_num);
        // Note: Don't return here - we still need to update the gauge needle below
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_GRAPH) {
        // Graph display mode - show LVGL chart
        update_graph_display_for_screen(screen_num);
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_POSITION) {
        // Position display mode - show lat/lon and UTC time from SignalK
        // Time: the display's clock (PGN 126992 / 129029), or an NMEA 0183
        // sentence's (RMC / ZDA)
        char dt[32];
        String tp = screen_src_path(screen_idx, POS_SRC_TIME);
        uint16_t tid = data_field_id_from_stored(tp);
        if (tp.length() == 0) dt[0] = '\0';
        else if (n0183_is_time_field(tid, nullptr)) { if (!n0183_datetime(tid, dt, sizeof(dt))) dt[0] = '\0'; }
        else { strncpy(dt, g_nav_datetime, sizeof(dt) - 1); dt[sizeof(dt) - 1] = '\0'; }
        position_display_update(screen_idx,
            src_lat(screen_idx, POS_SRC_LAT), src_lon(screen_idx, POS_SRC_LON), dt);
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_COMPASS) {
        // Compass display — heading from NMEA 2000 PGN 127250 (already in degrees)
        String hdg_path = String(screen_configs[screen_idx].number_path);
        if (hdg_path.length() == 0) hdg_path = String((int)N2K_HEADING);
        float hdg_deg = get_sensor_value_by_path(hdg_path);
        if (!isnan(hdg_deg)) {
            compass_display_update(screen_idx, hdg_deg, 0);
        }
        // BL / BR extra data fields
        // (label overrides: slot 0 bottom left, 1 bottom right)
        const char* fpaths[2] = { screen_configs[screen_idx].quad_bl_path, screen_configs[screen_idx].quad_br_path };
        for (int side = 0; side < 2; side++) {
            char buf[32]; String unit, desc;
            field_display(screen_idx, side, String(fpaths[side]), 0, buf, sizeof(buf), unit, desc);
            if (side == 0) compass_display_update_bl(screen_idx, buf, unit.c_str(), desc.c_str());
            else           compass_display_update_br(screen_idx, buf, unit.c_str(), desc.c_str());
        }
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_WIND) {
        // Wind screen — NMEA 2000 angles already in degrees, speeds in m/s
        // Each input from its chosen source (screen_sources.h); defaults are
        // the NMEA 2000 fields. Angles in degrees, speeds in m/s.
        const int si = screen_idx;
        auto ang = [si](int k) { return src_value(si, k, WIND_STALE_MS, true); };
        auto spd = [si](int k) { return src_value(si, k, WIND_STALE_MS, false); };
        WindInputs in;
        in.awa_deg  = ang(WIND_SRC_AWA);
        in.aws_ms   = spd(WIND_SRC_AWS);
        in.twa_deg  = ang(WIND_SRC_TWA);
        in.tws_ms   = spd(WIND_SRC_TWS);
        in.twd_deg  = ang(WIND_SRC_TWD);
        in.hdg_deg  = ang(WIND_SRC_HDG);
        in.hdg_true = src_heading_true(si, WIND_SRC_HDG);
        in.variation_deg = ang(WIND_SRC_VAR);
        if (isnan(in.variation_deg) && screen_src_is_default(si, WIND_SRC_VAR)) {
            // PGN 127258 by default, else the variation sent with the heading (PGN 127250)
            float var = get_fresh_value_by_path(String((int)N2K_MAGNETIC_VARIATION_HDG), WIND_STALE_MS);
            in.variation_deg = isnan(var) ? NAN : var * 57.2957795f;   // radians
        }
        in.stw_ms   = spd(WIND_SRC_STW);
        in.sog_ms   = spd(WIND_SRC_SOG);
        in.cog_deg  = ang(WIND_SRC_COG);
        in.set_deg  = ang(WIND_SRC_SET);
        in.drift_ms = spd(WIND_SRC_DRIFT);
        wind_display_update(screen_idx, &in);

        // Bottom fields: None = TWS / TWD, otherwise the chosen field
        // (label overrides: slot 0 bottom left, 1 bottom right)
        const char* fpaths[2] = { screen_configs[screen_idx].quad_bl_path, screen_configs[screen_idx].quad_br_path };
        for (int side = 0; side < 2; side++) {
            String p = String(fpaths[side]);
            if (p.length() == 0 || p == "0") {
                wind_display_update_field(screen_idx, side, 1, nullptr, "", get_custom_label(screen_idx, side));
                continue;
            }
            char buf[32]; String unit, desc;
            field_display(screen_idx, side, p, WIND_STALE_MS, buf, sizeof(buf), unit, desc);
            wind_display_update_field(screen_idx, side, 0, buf, unit.c_str(), desc.c_str());
        }
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_ATTITUDE) {
        // Attitude display: pitch / roll (degrees, less the Set Level offsets)
        // and rate of turn (°/s) from the screen's chosen sources
        float att_pitch = src_value(screen_idx, ATT_SRC_PITCH, 0, true);
        float att_roll  = src_value(screen_idx, ATT_SRC_ROLL, 0, true);
        float att_rot   = src_value(screen_idx, ATT_SRC_ROT, 0, true);   // rad/s fields → °/s
        float lvl_p = attitude_level_offset_for(screen_src_path(screen_idx, ATT_SRC_PITCH).c_str());
        float lvl_r = attitude_level_offset_for(screen_src_path(screen_idx, ATT_SRC_ROLL).c_str());
        attitude_display_update(screen_idx, isnan(att_pitch) ? 0.0f : att_pitch - lvl_p,
                                isnan(att_roll) ? 0.0f : att_roll - lvl_r, isnan(att_rot) ? 0.0f : att_rot);
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_ANCHOR) {
        // Anchor screen — COG/SOG (chosen sources); position: anchor_alarm_loop()
        float own_cog_deg = src_value(screen_idx, OWN_SRC_COG, 0, true);
        float own_sog_ms  = src_value(screen_idx, OWN_SRC_SOG, 0, false);
        // Depth source is stored in number_path as N2K field ID string (empty = none)
        float depth_m = NAN;
        if (screen_configs[screen_idx].number_path[0] != '\0') {
            depth_m = get_sensor_value_by_path(String(screen_configs[screen_idx].number_path));
        }
        anchor_display_update(screen_idx, own_cog_deg, own_sog_ms, depth_m);
        return;
    } else if (screen_configs[screen_idx].display_type == DISPLAY_TYPE_AIS) {
        // AIS radar display — N2K targets arrive via PGN handlers;
        // fall back to Signal K REST API when WiFi is connected and N2K is not running.
        if (!is_nmea2000_running()) {
            String sk_ip = get_signalk_server_ip();
            uint16_t sk_port = get_signalk_server_port();
            ais_fetch_targets(sk_ip.c_str(), sk_port);
        }
        // Own-boat nav data from the chosen sources
        float own_cog_deg = src_value(screen_idx, OWN_SRC_COG, 0, true);
        float own_sog_ms  = src_value(screen_idx, OWN_SRC_SOG, 0, false);
        float own_hdg_deg = src_value(screen_idx, OWN_SRC_HDG, 0, true);
        float own_sog = isnan(own_sog_ms) ? NAN : convert_speed(own_sog_ms);
        ais_display_update(screen_idx, src_lat(screen_idx, OWN_SRC_LAT), src_lon(screen_idx, OWN_SRC_LON),
                           own_cog_deg, own_sog, own_hdg_deg);
        return;
    }
    
    // If test mode is active, skip all live data updates
    extern bool test_mode;
    if (test_mode) return;

    // Default angles: top needles at 0°, bottom needles at 180°
    // Use the global `last_top_angle` / `last_bottom_angle` defined at file scope
    extern int16_t last_top_angle[6];
    extern int16_t last_bottom_angle[6];
    static bool initialized[6] = {false, false, false, false, false, false}; // Track if needles have been set to defaults

    lv_obj_t* top_needle = NULL;
    lv_obj_t* bottom_needle = NULL;
    ParamType top_type = PARAM_RPM;
    ParamType bottom_type = PARAM_COOLANT_TEMP;
    float top_value = 0.0f;
    float bottom_value = 0.0f;

    switch (screen_num) {
        case 1:  // RPM + Coolant Temp
            top_needle = ui_Needle;
            bottom_needle = ui_Lower_Needle;
            top_value = get_sensor_value(SCREEN1_RPM);
            bottom_value = get_sensor_value(SCREEN1_COOLANT_TEMP);
            top_type = PARAM_RPM;
            bottom_type = PARAM_COOLANT_TEMP;
            break;
        case 2:  // RPM + Fuel
            top_needle = ui_Needle2;
            bottom_needle = ui_Lower_Needle2;
            top_value = get_sensor_value(SCREEN2_RPM);
            bottom_value = get_sensor_value(SCREEN2_FUEL);
            top_type = PARAM_RPM;
            bottom_type = PARAM_FUEL;
            break;
        case 3:  // Coolant Temp + Exhaust Temp
            top_needle = ui_Needle3;
            bottom_needle = ui_Lower_Needle3;
            top_value = get_sensor_value(SCREEN3_COOLANT_TEMP);
            bottom_value = get_sensor_value(SCREEN3_EXHAUST_TEMP);
            top_type = PARAM_COOLANT_TEMP;
            bottom_type = PARAM_EXHAUST_TEMP;
            break;
        case 4:  // Fuel + Coolant Temp
            top_needle = ui_Needle4;
            bottom_needle = ui_Lower_Needle4;
            top_value = get_sensor_value(SCREEN4_FUEL);
            bottom_value = get_sensor_value(SCREEN4_COOLANT_TEMP);
            top_type = PARAM_FUEL;
            bottom_type = PARAM_COOLANT_TEMP;
            break;
        case 5:  // Oil Pressure + Coolant Temp
            top_needle = ui_Needle5;
            bottom_needle = ui_Lower_Needle5;
            top_value = get_sensor_value(SCREEN5_OIL_PRESSURE);
            bottom_value = get_sensor_value(SCREEN5_COOLANT_TEMP);
            top_type = PARAM_OIL_PRESSURE;
            bottom_type = PARAM_COOLANT_TEMP;
            break;
        default:
            return;
    }

    // Set defaults on first run, then use sensor data or keep defaults if no valid data
    int16_t top_angle, bottom_angle;
    
    if (!initialized[screen_num]) {
        // First run: set to defaults
        top_angle = 0;    // Top needles start at 0°
        bottom_angle = 180; // Bottom needles start at 180°
        initialized[screen_num] = true;
    } else {
        // Use sensor data if valid (not NAN); otherwise keep current position.
        // Previous logic excluded zero values (e.g. RPM==0) which prevented
        // needles from updating when a valid zero reading was present. Treat
        // any non-NAN value as valid here.
        if (!isnan(top_value)) {
            top_angle = value_to_angle_for_param(top_value, screen_num - 1, 0);  // 0 = top gauge
        } else {
            top_angle = last_top_angle[screen_num]; // Keep current position if no valid data
        }

        if (!isnan(bottom_value)) {
            bottom_angle = value_to_angle_for_param(bottom_value, screen_num - 1, 1);  // 1 = bottom gauge
        } else {
            bottom_angle = last_bottom_angle[screen_num]; // Keep current position if no valid data
        }
    }


    // Reduced debug output for production build

    animate_generic_needle(top_needle, last_top_angle[screen_num], top_angle, false);
    animate_generic_needle(bottom_needle, last_bottom_angle[screen_num], bottom_angle, true);

    // Update dynamic icon recoloring for this screen/gauges based on current values
    lv_obj_t* top_icon = NULL;
    lv_obj_t* bottom_icon = NULL;

    switch (screen_num) {
        case 1:
            top_icon = ui_TopIcon1;
            bottom_icon = ui_BottomIcon1;
            break;
        case 2:
            top_icon = ui_TopIcon2;
            bottom_icon = ui_BottomIcon2;
            break;
        case 3:
            top_icon = ui_TopIcon3;
            bottom_icon = ui_BottomIcon3;
            break;
        case 4:
            top_icon = ui_TopIcon4;
            bottom_icon = ui_BottomIcon4;
            break;
        case 5:
            top_icon = ui_TopIcon5;
            bottom_icon = ui_BottomIcon5;
            break;
        default:
            break;
    }

    if (top_icon) _ui_apply_icon_style(top_icon, screen_num - 1, 0);
    if (bottom_icon) _ui_apply_icon_style(bottom_icon, screen_num - 1, 1);
}

// Move the specified gauge (top/bottom) on a given screen to the specified angle for testing
void test_move_gauge(int screen, int gauge, int angle) {
    // screen: 0-4 (Screen1..Screen5), gauge: 0=top, 1=bottom
    lv_obj_t* top_needles[5] = {ui_Needle, ui_Needle2, ui_Needle3, ui_Needle4, ui_Needle5};
    lv_obj_t* bottom_needles[5] = {ui_Lower_Needle, ui_Lower_Needle2, ui_Lower_Needle3, ui_Lower_Needle4, ui_Lower_Needle5};
    extern int16_t last_top_angle[6];
    extern int16_t last_bottom_angle[6];
    if (screen < 0 || screen > 4) {
        // Debug output disabled for performance
        return;
    }
    int idx = screen + 1; // last_*_angle arrays are 1-based (Screen1..Screen5)
    // Debug output disabled for performance
    if (gauge == 0) {
        // Top gauge (line)
        if (top_needles[screen]) {
            lv_anim_t a;
            lv_anim_init(&a);
            lv_anim_set_var(&a, top_needles[screen]);
            lv_anim_set_exec_cb(&a, needle_anim_cb);
            lv_anim_set_values(&a, last_top_angle[idx], angle);
            lv_anim_set_time(&a, 500);
            lv_anim_set_path_cb(&a, lv_anim_path_linear);
            lv_anim_start(&a);
            last_top_angle[idx] = angle;
        } else {
            // Debug output disabled for performance
        }
    } else if (gauge == 1) {
        // Bottom gauge (line)
        if (bottom_needles[screen]) {
            lv_anim_t a;
            lv_anim_init(&a);
            lv_anim_set_var(&a, bottom_needles[screen]);
            lv_anim_set_exec_cb(&a, lower_needle_anim_cb);
            lv_anim_set_values(&a, last_bottom_angle[idx], angle);
            lv_anim_set_time(&a, 500);
            lv_anim_set_path_cb(&a, lv_anim_path_linear);
            lv_anim_start(&a);
            last_bottom_angle[idx] = angle;
        } else {
            // Debug output disabled for performance
        }
    } else {
        // Debug output disabled for performance
    }
}

// ── Screen backgrounds ───────────────────────────────────────────────────
// LVGL draws the whole 800 px panel, and displays laid out for 480x480 sit in
// the middle of it. Each screen gets its display's background colour, so the
// areas either side of a 480 layout match it.
static lv_color_t parse_hex_rgb(const char* s, lv_color_t def) {
    if (!s || s[0] != '#') return def;
    char* end = nullptr;
    long v = strtol(s + 1, &end, 16);
    if (end != s + 7) return def;                         // needs exactly "#RRGGBB"
    return lv_color_make((v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF);
}

// Background colour of screen s (0-based) as its display draws it; black when
// the background is an image or the display type uses a fixed background.
static lv_color_t screen_bar_color(int s) {
    const ScreenConfig& c = screen_configs[s];
    const lv_color_t black = lv_color_black();
    bool custom = strcmp(c.background_path, "Custom Color") == 0;
    switch (c.display_type) {
        case DISPLAY_TYPE_NUMBER:
        case DISPLAY_TYPE_DUAL:
        case DISPLAY_TYPE_QUAD:
        case DISPLAY_TYPE_HEX:
        case DISPLAY_TYPE_OCTO:
        case DISPLAY_TYPE_GRAPH:
        case DISPLAY_TYPE_POSITION:
            return custom ? parse_hex_rgb(c.number_bg_color, black) : black;
        case DISPLAY_TYPE_COMPASS:
        case DISPLAY_TYPE_WIND:                           // always use their colour setting
            return parse_hex_rgb(c.number_bg_color, black);
        case DISPLAY_TYPE_AIS:                            // same default as ais_display.cpp
            return parse_hex_rgb(c.number_bg_color[0] ? c.number_bg_color : "#001020", black);
        default:                                          // gauges, attitude, anchor
            return black;
    }
}

// Called from loop(). Only touches a screen when its colour changes
// (settings saved), as setting a style redraws the screen.
static void update_screen_backgrounds() {
    static uint32_t last_check = 0;
    uint32_t now = millis();
    if (now - last_check < 150) return;
    last_check = now;
    for (int s = 0; s < NUM_SCREENS; ++s) {
        lv_obj_t* scr = ui_screen_obj(s);
        if (!scr) continue;
        lv_color_t col = screen_bar_color(s);
        if (lv_obj_get_style_bg_color(scr, LV_PART_MAIN).full != col.full)
            lv_obj_set_style_bg_color(scr, col, 0);
    }
}

// ets_printf writes directly to hardware UART0 (visible on CH343 monitor)
// even when Serial uses USB-OTG CDC (ARDUINO_USB_CDC_ON_BOOT=1).
extern "C" int ets_printf(const char *fmt, ...);

void setup() {
    // Immediate hardware UART0 marker - visible on CH343 even before USB CDC comes up
    ets_printf("\r\n\r\n*** SETUP() START ***\r\n");

    // Configure the CH422G IO expander first: its first write sets TP_RST,
    // LCD_RST and SD_CS high, the backlight off, and CAN_SEL high so GPIO19/20
    // go to the CAN transceiver (NMEA 2000) instead of the native USB port.
    I2C_Init();
    delay(10); // let Wire bus settle before I2C transactions
    detect_expander_address();

#if defined(BOARD_WAVESHARE_7INCH)
    TCA9554PWR_Init();
#else
    if (is_board_v4()) {
      // V4 (CH32V003): Write OUTPUT before DIR to prevent buzzer glitch.
      // CH32V003 powers on with output latch=0xFF (all HIGH). Writing DIR=0xFF
      // first would momentarily drive BEE_EN HIGH (buzzer on) before OUTPUT=0x3A
      // silences it. Writing OUTPUT first ensures safe levels before any pin
      // becomes an output.
      //
      // Keep TP_RST LOW during init (OUT_NORMAL & ~0x02 = 0x38) so GT911 is held
      // in reset while we prepare. GT911 address selection follows below.
      I2C_Write_EXIO(CH32V003_OUTPUT_REG, CH32V003_OUT_NORMAL & ~0x02u); // TP_RST LOW
      I2C_Write_EXIO(CH32V003_DIR_REG, CH32V003_DIR_ALL_OUT);

      // GT911 address selection: with CH32V003 DIR=0xFF and OUTPUT bit2=0,
      // EXIO2 (TP_INT) is driven LOW by CH32V003. We also drive GPIO16 LOW to
      // guarantee INT is LOW even if CH32V003 state is corrupted (e.g. after
      // esptool upload partially corrupted the DIR register via I2C bus recovery).
      // TP_RST is already LOW from the write above — release it HIGH now with
      // INT guaranteed LOW → GT911 latches address 0x5D.
      pinMode(GT911_INT_PIN, OUTPUT);
      digitalWrite(GT911_INT_PIN, LOW);
      delay(50);                                                  // hold RST LOW
      I2C_Write_EXIO(CH32V003_OUTPUT_REG, CH32V003_OUT_NORMAL);  // TP_RST HIGH, INT via EXIO2 still LOW
      delay(120);                                                 // GT911 boots at 0x5D
      pinMode(GT911_INT_PIN, INPUT);                             // release GPIO16; EXIO2 still drives INT
      ets_printf("[GT911] address pre-selected 0x5D via RST sequence\r\n");
    } else {
      // V3 (TCA9554): Write output latch before switching to output mode
      Set_EXIOS(0xDF);             // bit5=0 (PIN6 LOW on V3)
      TCA9554PWR_Init(0x00);       // CONFIG = all outputs
    }
#endif
    ets_printf("*** IO expander configured ***\r\n");

    // Serial for debugging - with timeout
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(0);  // Non-blocking serial (USB CDC only; UART0 here on the 7" board)
#endif
    Serial.begin(115200);
    delay(500);

    ets_printf("*** Serial.begin done ***\r\n");
    Serial.println("\n\n=== ESP32 7\" Display (Waveshare ESP32-S3-Touch-LCD-7) Starting ===");
    Serial.printf("Firmware version: %s\n", FW_VERSION);
    // Where the big tables went (should be PSRAM) and internal RAM at start-up
    psram_report("screen_configs", screen_configs, NUM_SCREENS * sizeof(ScreenConfig));
    Serial.printf("[MEM] boot: iRAM free=%u largest=%u\n",
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                  heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    Serial.flush();
    
    ets_printf("*** I2C+expander done ***\r\n");
    Serial.println("I2C and IO expander initialized");
    Serial.flush();

    // Initialize the on-board RTC (PCF85063) for local timekeeping
    PCF85063_Init();
    Serial.println("RTC (PCF85063) initialized");
    Serial.flush();
    
    // (The TF card has its own SPI pins on this board; nothing is shared with
    // the display, so no shared-bus set-up is needed here.)

    // Quiet logging for display initialization
    esp_log_level_set("st7701_rgb", ESP_LOG_WARN);
    esp_log_level_set("esp_lcd", ESP_LOG_WARN);
    esp_log_level_set("esp_panel", ESP_LOG_WARN);

    // Initialize the display
    LCD_Init();

    // Heap integrity check — narrow down PSRAM corruption source
    if (!heap_caps_check_integrity_all(true)) {
        ets_printf("[HEAP] *** CORRUPTION detected AFTER LCD_Init ***\r\n");
    } else {
        ets_printf("[HEAP] OK after LCD_Init (PSRAM free=%u)\r\n",
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    }

    // Initialize GT911 touch controller.
    // V4: Waveshare approach — no reset, just probe both addresses.
    // V3: reset with INT=LOW to force address 0x5D, attach interrupt.
    Touch_Init();
    Serial.println("Touch controller initialized");
    Serial.flush();

    // Heap integrity check after touch init
    if (!heap_caps_check_integrity_all(true)) {
        ets_printf("[HEAP] *** CORRUPTION detected AFTER Touch_Init ***\r\n");
    }

    // Stage 3: Full SD re-init now that the display has finished taking the SPI pins
    Serial.println("SD: now performing SD_MMC.begin('/sdcard', true) after display init");
    if (SD_Init() == ESP_OK) {
        Serial.println("SD_Init: success");
    } else {
        Serial.println("SD_Init: failed");
    }
    Serial.println("SD card initialized");
    Serial.flush();
    Serial.print("LCD initialized at ");
    Serial.print(ESP_PANEL_LCD_RGB_TIMING_FREQ_HZ / 1000000);  // MHz
    Serial.println("MHz pixel clock");
    Serial.flush();

    Serial.println("SD: re-enabling (expander CS) after LCD vendor init and checking health");
    SD_D3_EN();
    vTaskDelay(pdMS_TO_TICKS(20));
    SD_RecoveryCheck();

    // Ensure backlight is on for normal operation
    Set_Backlight(100);


    
    // Load persisted preferences BEFORE initializing the UI so dynamic image paths
    // are available during screen construction.
    load_preferences();

    // LVGL
    Lvgl_Init();

    // Heap integrity check after LVGL init (allocates large PSRAM buffers + DMA)
    if (!heap_caps_check_integrity_all(true)) {
        ets_printf("[HEAP] *** CORRUPTION detected AFTER Lvgl_Init ***\r\n");
    } else {
        ets_printf("[HEAP] OK after Lvgl_Init (PSRAM free=%u)\r\n",
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    }

    // Initialize RGB565 binary image decoder (fast loading, no PNG decode overhead)
    rgb565_decoder_init();
    Serial.println("RGB565 decoder initialized");
    Serial.flush();

    ui_init();  // Load SquareLine UI
    night_mode_init_overlays();  // Create night mode overlays on all screens
    Serial.println("LVGL and UI initialized");
    Serial.flush();

    // Try to apply persisted screen visuals at boot. If apply fails (no UI objects yet or no assets),
    // show fallback error screen to help users who haven't uploaded configs or assets.
    bool applied_boot = apply_all_screen_visuals();
    if (!applied_boot) {
        // No visuals applied — show a simple error message so user sees a diagnostics message
        // after LVGL is initialized (calling LVGL APIs is safe now).
        show_fallback_error_screen_if_needed();
    }

    
    // Apply persisted needle styles (colors, widths, lengths, pivot)
    apply_all_needle_styles();

    // Initialize all needles to default positions
    initialize_needle_positions();
    Serial.println("Needle positions initialized");
    Serial.flush();
    
    // Initialize gauge configuration
    gauge_config_init();
    Serial.println("Gauge configuration loaded");
    Serial.flush();

    // Setup auto-scroll timer if configured
    extern uint16_t auto_scroll_sec;
    if (auto_scroll_sec > 0) {
        set_auto_scroll_interval(auto_scroll_sec);
    }
    
    // Initialize sensor mutex for thread-safe access
    init_sensor_mutex();
    
    // Enable WiFi with optimizations
    Serial.println("Starting WiFi setup...");
    Serial.flush();
    setup_network();
    Serial.println("WiFi setup complete");
    g_last_activity_ms = millis(); // start the inactivity timer after boot
    Serial.flush();

    // Heap integrity check after WiFi/network init
    if (!heap_caps_check_integrity_all(true)) {
        ets_printf("[HEAP] *** CORRUPTION detected AFTER setup_network ***\r\n");
    }
    
    // Attitude screen level offsets (pitch/roll come from NMEA 2000)
    attitude_load_calibration();

    // Start NMEA 2000 CAN bus listener
    Serial.println("Starting NMEA 2000...");
    Serial.flush();
    enable_nmea2000();

    // NMEA 0183 on the RS485 terminal (if switched on in Data Setup)
    nmea0183_begin();

    // I2C motion sensor (if chosen in Data Setup): connects to the last choice
    imu_begin();

    Serial.println("Display initialized with WiFi optimizations.");
    Serial.print("WiFi SSID: ");
    Serial.println(WiFi.SSID());
    Serial.print("WiFi IP: ");
    Serial.println(WiFi.localIP());
    Serial.println("Browse to the IP above (or <hostname>.local if a hostname is set) to configure the display");
    Serial.flush();
}

void loop() {
    config_server.handleClient();
    config_backup_loop();      // restarts after a configuration was loaded from a file
    // I2C motion sensor: here, before the early returns below, so it keeps
    // reading while the settings page is open (its live readout uses it).
    // Same task as the touch screen and IO expander, which share the bus.
    imu_loop();
    imu_cal_screen_update();   // the calibration steps on the display, while one is running
    poll_wifi_scan();   // collect background WiFi scan results without blocking

    // Internal RAM once a minute, so logs show how close to the limit it runs
    static unsigned long last_mem_log = 0;
    if (millis() - last_mem_log >= 60000) {
        last_mem_log = millis();
        // loop_stack_free: the least loop() stack left unused so far (bytes)
        Serial.printf("[MEM] iRAM=%u largest=%u min=%u loop_stack_free=%u\n",
                      heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                      heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                      heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                      (unsigned)uxTaskGetStackHighWaterMark(NULL));
    }

#ifdef ENABLE_RGB_DIAG
    // Panel timing every 5 s. A frame is ~34 ms at 12 MHz. max_gap only shows
    // how late the frame-done interrupt ran: the panel keeps its own timing
    // when its DMA runs short of PSRAM bandwidth, so the flicker that causes
    // doesn't show here.
    static unsigned long last_rgb_log = 0;
    if (millis() - last_rgb_log >= 5000) {
        last_rgb_log = millis();
        char areas[96];
        Lvgl_FlushAreaInfo(areas, sizeof(areas));
        Serial.printf("[RGB] frames=%u max_gap=%u us | lvgl flushes=%u max_flush=%u us %s | screen=%d\n",
                      (unsigned)get_vsync_count(), (unsigned)get_vsync_max_gap_us(),
                      (unsigned)get_flush_count(), (unsigned)get_flush_max_us(),
                      areas, ui_get_current_screen());
        reset_vsync_stats();
        reset_flush_stats();
    }
#endif

    anchor_alarm_loop();       // before the screen-off check and the early returns below

    // --- Screen-off timeout ---------------------------------------------------
    // g_last_activity_ms is updated on every touch in Lvgl_Touchpad_Read().
    // When the timeout fires: backlight off (WiFi stays awake).
    // Wake is handled in Lvgl_Touchpad_Read(): first touch restores everything
    // and is swallowed so it doesn't trigger a UI action.
    if (screen_off_timeout_min > 0) {
        uint32_t now_ms = millis();
        uint32_t timeout_ms = (uint32_t)screen_off_timeout_min * 60UL * 1000UL;
        if (!g_screen_is_off && (now_ms - g_last_activity_ms >= timeout_ms)) {
            g_screen_is_off = true;
            Set_Backlight(0);
            // WiFi stays awake: the display still needs its data for alarms
            // and the buzzer, and modem sleep makes pings and the web page
            // unreliable.
            Serial.println("[SCREEN] Screen off (backlight off)");
        }
    }
    // -------------------------------------------------------------------------

    // --- RTC is the sole clock source for display ----------------------------
    // RTC drives g_nav_datetime every second.
    // SK datetime (g_sk_datetime) only syncs TO the RTC at startup and then
    // every 10 minutes — it never touches g_nav_datetime directly.
    {
        static uint32_t last_rtc_read_ms   = 0;
        static uint32_t last_rtc_sync_ms   = 0;
        static char     prev_sk_datetime[32] = {0};
        uint32_t now = millis();

        // Sync SignalK → RTC when a new SK datetime arrives (at startup + every 10 min)
        if (g_sk_datetime[0] != '\0' &&
            strcmp(g_sk_datetime, prev_sk_datetime) != 0 &&
            (now - last_rtc_sync_ms > 600000UL || last_rtc_sync_ms == 0))
        {
            int yr, mo, dy, hr, mn, sc;
            if (sscanf(g_sk_datetime, "%d-%d-%dT%d:%d:%d", &yr, &mo, &dy, &hr, &mn, &sc) == 6) {
                datetime_t rtc_time = {};
                rtc_time.year   = (uint16_t)yr;
                rtc_time.month  = (uint8_t)mo;
                rtc_time.day    = (uint8_t)dy;
                rtc_time.hour   = (uint8_t)hr;
                rtc_time.minute = (uint8_t)mn;
                rtc_time.second = (uint8_t)sc;
                PCF85063_Set_All(rtc_time);
                last_rtc_sync_ms = now;
                Serial.printf("[RTC] Synced from SignalK: %04d-%02d-%02dT%02d:%02d:%02d\n",
                              yr, mo, dy, hr, mn, sc);
            }
            strncpy(prev_sk_datetime, g_sk_datetime, 31);
        }

        // Read RTC every second — this is the ONLY writer to g_nav_datetime
        if (now - last_rtc_read_ms >= 1000) {
            last_rtc_read_ms = now;
            datetime_t t = {};
            PCF85063_Read_Time(&t);
            if (t.year >= 2024) {
                snprintf(g_nav_datetime, sizeof(g_nav_datetime),
                         "%04d-%02d-%02dT%02d:%02d:%02dZ",
                         t.year, t.month, t.day, t.hour, t.minute, t.second);
            }
        }
    }
    // -------------------------------------------------------------------------

    // Use Signal K data instead of demo animation
    static int16_t needle_angle = 0;
    static int16_t lower_needle_angle = 0;
    static unsigned long last_needle_update = 0;
    
    // Switch to Signal K mode
    static bool use_demo_mode = false;
    
    // Skip all widget access when error screen replaced UI (widgets destroyed)
    if (g_error_screen_active) {
        // Still process deferred visual apply so web UI config saves can rebuild screens
        if (g_pending_visual_apply) {
            g_pending_visual_apply = false;
            // Rebuild all screens from the new config
            if (apply_all_screen_visuals()) {
                g_error_screen_active = false;
                Serial.println("[LOOP] Error screen cleared — config applied successfully");
            }
        }
        // Only run web server + LVGL timer, no gauge/needle/icon updates
        Lvgl_Loop();
        return;
    }

    // Check if in setup mode - use preview angles instead of Signal K data
    if (gauge_is_setup_mode()) {
        int16_t top_angle = gauge_get_preview_top_angle();
        int16_t bottom_angle = gauge_get_preview_bottom_angle();
        rotate_needle(top_angle);
        rotate_lower_needle(bottom_angle);
    } else if (use_demo_mode) {
        needle_angle = (needle_angle + 1) % 360;
        lower_needle_angle = (lower_needle_angle + 2) % 360;
        
        rotate_needle(needle_angle);
        rotate_lower_needle(lower_needle_angle);
    } else if (!is_n2k_updates_paused() && !is_signalk_ws_paused()) {
        // Update needles/displays every 100ms for smooth operation.
        // Skip entirely when config page is open to prevent LVGL races.
        unsigned long now = millis();
        if (now - last_needle_update >= 100) {
            int current_screen = ui_get_current_screen();

            // If the visible screen changed since last update, force-apply
            // the stored angles to the needle objects so the display shows
            // the last-known values immediately (even if angles match).
            static int last_seen_screen = 0;
            if (current_screen != last_seen_screen) {
                extern int16_t last_top_angle[6];
                extern int16_t last_bottom_angle[6];
                lv_obj_t* top_needle = NULL;
                lv_obj_t* bottom_needle = NULL;
                switch (current_screen) {
                    case 1: top_needle = ui_Needle; bottom_needle = ui_Lower_Needle; break;
                    case 2: top_needle = ui_Needle2; bottom_needle = ui_Lower_Needle2; break;
                    case 3: top_needle = ui_Needle3; bottom_needle = ui_Lower_Needle3; break;
                    case 4: top_needle = ui_Needle4; bottom_needle = ui_Lower_Needle4; break;
                    case 5: top_needle = ui_Needle5; bottom_needle = ui_Lower_Needle5; break;
                    default: break;
                }
                // Directly invoke the animation callbacks to set the line points
                // immediately (no animation) so the visual state matches the
                // stored angles.
                if (top_needle) needle_anim_cb(top_needle, last_top_angle[current_screen]);
                if (bottom_needle) lower_needle_anim_cb(bottom_needle, last_bottom_angle[current_screen]);
                last_seen_screen = current_screen;

                // Re-subscribe to only the active screen's SignalK paths
                subscribe_to_active_screen(current_screen);

                // If a save happened while this screen was inactive, re-apply its visuals
                // NOW while it is active so LVGL actually renders them.
                int cs0 = current_screen - 1;
                if (cs0 >= 0 && cs0 < 5 && g_screens_need_apply[cs0]) {
                    g_screens_need_apply[cs0] = false;
                    Serial.printf("[LOOP] lazy apply for screen %d\n", cs0);
                    apply_screen_visuals_for_one(cs0);
                }
            }

            update_needles_for_screen(current_screen);
            
            // Dial screens: their highest / lowest, shown or not
            for (int ds = 0; ds < NUM_SCREENS; ds++)
                for (int du = 0; du < dial_count(screen_configs[ds].display_type); du++)
                    dial_peak_sample(ds, du, dial_value(ds, du));

            // Navigation tape graphs: a sample for each, shown or not
            // (nav_display.cpp keeps it only as often as its time range needs)
            for (int ns = 0; ns < NUM_SCREENS; ns++) {
                ScreenConfig* nc = &screen_configs[ns];
                if (nc->display_type != DISPLAY_TYPE_NAV) continue;
                for (int side = 0; side < 2; side++) {
                    if (!nc->nav_graph_on[side] && !nav_graph_stat(nc->nav_graph_opts[side])) continue;
                    String p = String(nav_field_path(nc, side == 0 ? NAV_LEFT_TAPE : NAV_RIGHT_TAPE));
                    p.trim();
                    float v = NAN;
                    if (p.length() && p != "0") {
                        v = get_fresh_value_by_path(p, NAV_STALE_MS);
                        String u = get_sensor_unit_by_path(p);
                        if (!isnan(v)) v = level_adjust(p, convert_unit(v, u, p, u));   // as the tape shows it
                    }
                    nav_graph_sample(ns, side, v);
                }
            }

            // Background graph data collection for non-visible graph screens
            // This ensures PSRAM buffers keep accumulating data even when swiped away
            for (int bg = 0; bg < NUM_SCREENS; bg++) {
                if (bg == (current_screen - 1)) continue;  // Active screen handled above
                if (screen_configs[bg].display_type != DISPLAY_TYPE_GRAPH) continue;
                update_graph_display_for_screen(bg + 1);  // 1-based screen number
            }
            
            last_needle_update = now;
        }
        
        // Update icon styles and optionally trigger buzzer alerts per configured zone
        {
            static int last_zone_state[2] = {-1, -1}; // last selected zone per gauge (top=0,bottom=1)
            unsigned long ALERT_COOLDOWN_MS = 60000;
            // Use user-configured buzzer cooldown (seconds) from settings. 0 => constant (no cooldown)
            extern uint16_t buzzer_cooldown_sec;
            if (buzzer_cooldown_sec == 0) ALERT_COOLDOWN_MS = 0;
            else ALERT_COOLDOWN_MS = (unsigned long)buzzer_cooldown_sec * 1000UL;

            int current_screen = ui_get_current_screen();
            int screen_idx = current_screen - 1;
            if (screen_idx < 0) screen_idx = 0;

            // Map icons for convenience
            lv_obj_t* icons[2] = { NULL, NULL };
            switch (current_screen) {
                case 1: icons[0] = ui_TopIcon1; icons[1] = ui_BottomIcon1; break;
                case 2: icons[0] = ui_TopIcon2; icons[1] = ui_BottomIcon2; break;
                case 3: icons[0] = ui_TopIcon3; icons[1] = ui_BottomIcon3; break;
                case 4: icons[0] = ui_TopIcon4; icons[1] = ui_BottomIcon4; break;
                case 5: icons[0] = ui_TopIcon5; icons[1] = ui_BottomIcon5; break;
                default: break;
            }

            // Determine runtime values for top/bottom gauges for this screen
            float runtime_val[2] = { NAN, NAN };
            switch (current_screen) {
                case 1:
                    runtime_val[0] = get_sensor_value(SCREEN1_RPM);
                    runtime_val[1] = get_sensor_value(SCREEN1_COOLANT_TEMP);
                    break;
                case 2:
                    runtime_val[0] = get_sensor_value(SCREEN2_RPM);
                    runtime_val[1] = get_sensor_value(SCREEN2_FUEL);
                    break;
                case 3:
                    runtime_val[0] = get_sensor_value(SCREEN3_COOLANT_TEMP);
                    runtime_val[1] = get_sensor_value(SCREEN3_EXHAUST_TEMP);
                    break;
                case 4:
                    runtime_val[0] = get_sensor_value(SCREEN4_FUEL);
                    runtime_val[1] = get_sensor_value(SCREEN4_COOLANT_TEMP);
                    break;
                case 5:
                    runtime_val[0] = get_sensor_value(SCREEN5_OIL_PRESSURE);
                    runtime_val[1] = get_sensor_value(SCREEN5_COOLANT_TEMP);
                    break;
                default:
                    break;
            }

            // For each gauge, choose zone and optionally trigger buzzer if configured
            for (int g = 0; g < 2; ++g) {
                lv_obj_t* icon = icons[g];
                if (icon == NULL) continue;
                // Only apply gauge zone logic for gauge-type screens
                // (number/dual/quad/graph screens use their own alarm checks)
                if (screen_configs[screen_idx].display_type != DISPLAY_TYPE_GAUGE &&
                    screen_configs[screen_idx].display_type != DISPLAY_TYPE_GAUGE_NUMBER) continue;

                float val = runtime_val[g];
                int chosen_zone = -1;
                // Prefer the most specific matching zone (smallest range) so
                // narrow alert zones win when ranges overlap.
                float best_range = 1e30f;
                for (int z = 1; z <= 4; ++z) {
                    float mn = screen_configs[screen_idx].min[g][z];
                    float mx = screen_configs[screen_idx].max[g][z];
                    if (mn == mx) continue;
                    if (!isnan(val) && val >= mn && val <= mx) {
                        float range = mx - mn;
                        if (range < best_range) { best_range = range; chosen_zone = z; }
                    }
                }
                // If no numeric match but there is a configured zone and value is NaN,
                // pick the first configured zone (fallback behavior).
                if (chosen_zone == -1 && isnan(val)) {
                    for (int z = 1; z <= 4; ++z) {
                        float mn = screen_configs[screen_idx].min[g][z];
                        float mx = screen_configs[screen_idx].max[g][z];
                        if (mn != mx) { chosen_zone = z; break; }
                    }
                }
                if (chosen_zone == -1) chosen_zone = 1;
                int current_state = chosen_zone - 1;

                // Make icon visible and apply style for the chosen zone when it changes
                if (current_state != last_zone_state[g]) {
                    lv_obj_clear_flag(icon, LV_OBJ_FLAG_HIDDEN);
                    _ui_apply_icon_style(icon, screen_idx, g);
                    last_zone_state[g] = current_state;
                }

                // Check buzzer for Per-screen mode every cycle (not only on zone-change)
                bool buz_enabled = (screen_configs[screen_idx].buzzer[g][chosen_zone] != 0);
                unsigned long now = millis();
                bool cooldown_expired = (now - last_buzzer_time > ALERT_COOLDOWN_MS);
                if (buzzer_mode == 2 && buz_enabled && (first_run_buzzer || cooldown_expired)) {
                    if (now - last_alarm_log_time > ALARM_LOG_INTERVAL_MS) {
                        printf("[ALERT] screen=%d gauge=%d chosen_zone=%d val=%.2f buz_enabled=%d first_run=%d cooldown_expired=%d\n",
                               screen_idx, g, chosen_zone, val, (int)buz_enabled, (int)first_run_buzzer, (int)cooldown_expired);
                        last_alarm_log_time = now;
                    }
                    trigger_buzzer_alert();
                    last_buzzer_time = now;
                    first_run_buzzer = false;
                }
            }

            // If Global buzzer mode is enabled, scan all screens for any configured buzzer zones
            if (buzzer_mode == 1) {
                unsigned long now = millis();
                bool cooldown_expired = (now - last_buzzer_time > ALERT_COOLDOWN_MS);
                if (first_run_buzzer || cooldown_expired) {
                    bool fired = false;
                    for (int s = 0; s < NUM_SCREENS && !fired; ++s) {
                        // For each gauge on screen s
                        for (int g = 0; g < 2 && !fired; ++g) {
                            // Only check gauge zones for gauge-type screens
                            if (screen_configs[s].display_type != DISPLAY_TYPE_GAUGE &&
                                screen_configs[s].display_type != DISPLAY_TYPE_GAUGE_NUMBER) continue;
                            // Get runtime value for that screen/gauge
                            float rval = NAN;
                            switch (s+1) {
                                case 1: rval = (g==0) ? get_sensor_value(SCREEN1_RPM) : get_sensor_value(SCREEN1_COOLANT_TEMP); break;
                                case 2: rval = (g==0) ? get_sensor_value(SCREEN2_RPM) : get_sensor_value(SCREEN2_FUEL); break;
                                case 3: rval = (g==0) ? get_sensor_value(SCREEN3_COOLANT_TEMP) : get_sensor_value(SCREEN3_EXHAUST_TEMP); break;
                                case 4: rval = (g==0) ? get_sensor_value(SCREEN4_FUEL) : get_sensor_value(SCREEN4_COOLANT_TEMP); break;
                                case 5: rval = (g==0) ? get_sensor_value(SCREEN5_OIL_PRESSURE) : get_sensor_value(SCREEN5_COOLANT_TEMP); break;
                                default: rval = NAN; break;
                            }
                            int chosen_zone = -1;
                            float best_range = 1e30f;
                            for (int z = 1; z <= 4; ++z) {
                                float mn = screen_configs[s].min[g][z];
                                float mx = screen_configs[s].max[g][z];
                                if (mn == mx) continue;
                                if (!isnan(rval) && rval >= mn && rval <= mx) {
                                    float range = mx - mn;
                                    if (range < best_range) { best_range = range; chosen_zone = z; }
                                }
                            }
                            if (chosen_zone == -1 && isnan(rval)) {
                                for (int z = 1; z <= 4; ++z) {
                                    float mn = screen_configs[s].min[g][z];
                                    float mx = screen_configs[s].max[g][z];
                                    if (mn != mx) { chosen_zone = z; break; }
                                }
                            }
                            if (chosen_zone == -1) chosen_zone = 1;
                            bool buz_enabled = (screen_configs[s].buzzer[g][chosen_zone] != 0);
                            if (buz_enabled) {
                                if (now - last_alarm_log_time > ALARM_LOG_INTERVAL_MS) {
                                    printf("[ALERT-GLOBAL] screen=%d gauge=%d chosen_zone=%d val=%.2f buz_enabled=%d\n",
                                           s, g, chosen_zone, rval, (int)buz_enabled);
                                    last_alarm_log_time = now;
                                }
                                trigger_buzzer_alert();
                                last_buzzer_time = now;
                                first_run_buzzer = false;
                                fired = true;
                                break;
                            }
                        }
                        // Also check number display alarms for this screen
                        if (!fired && screen_configs[s].display_type == DISPLAY_TYPE_NUMBER) {
                            String npath = String(screen_configs[s].number_path);
                            if (npath.length() > 0) {
                                float nval = get_sensor_value_by_path(npath);
                                if (!isnan(nval)) {
                                    bool low_trip  = screen_configs[s].buzzer[0][1] && (nval < screen_configs[s].min[0][1]);
                                    bool high_trip = screen_configs[s].buzzer[0][2] && (nval > screen_configs[s].max[0][2]);
                                    if (low_trip || high_trip) {
                                        trigger_buzzer_alert();
                                        last_buzzer_time = now;
                                        first_run_buzzer = false;
                                        fired = true;
                                    }
                                }
                            }
                        }
                        // Check dual display alarms: top=g0 z1/2, bottom=g1 z1/2
                        if (!fired && screen_configs[s].display_type == DISPLAY_TYPE_DUAL) {
                            float dv[2] = {
                                get_sensor_value_by_path(String(screen_configs[s].dual_top_path)),
                                get_sensor_value_by_path(String(screen_configs[s].dual_bottom_path))
                            };
                            for (int ch = 0; ch < 2 && !fired; ch++) {
                                if (isnan(dv[ch])) continue;
                                bool lt = screen_configs[s].buzzer[ch][1] && (dv[ch] < screen_configs[s].min[ch][1]);
                                bool ht = screen_configs[s].buzzer[ch][2] && (dv[ch] > screen_configs[s].max[ch][2]);
                                if (lt || ht) {
                                    trigger_buzzer_alert(); last_buzzer_time = now;
                                    first_run_buzzer = false; fired = true;
                                }
                            }
                        }
                        // Check Quad / Hex / Octo alarms (see multi_slot_low/high)
                        if (!fired && multi_value_count(screen_configs[s].display_type) > 0) {
                            ScreenConfig* mc = &screen_configs[s];
                            int mcount = multi_value_count(mc->display_type);
                            for (int q = 0; q < mcount && !fired; q++) {
                                const char* qp = multi_slot_path(mc, q);
                                if (!qp || !qp[0]) continue;
                                float qv = get_sensor_value_by_path(String(qp));
                                if (isnan(qv)) continue;
                                bool lt = multi_slot_low_buz(mc, q)  && (qv < multi_slot_low(mc, q));
                                bool ht = multi_slot_high_buz(mc, q) && (qv > multi_slot_high(mc, q));
                                if (lt || ht) {
                                    trigger_buzzer_alert(); last_buzzer_time = now;
                                    first_run_buzzer = false; fired = true;
                                }
                            }
                        }
                        // Dial: a sector with its buzzer on
                        for (int du = 0; !fired && du < dial_count(screen_configs[s].display_type); du++) {
                            if (dial_alarm_sector(dial_cfg(&screen_configs[s], du), dial_value(s, du)) < 0) continue;
                            trigger_buzzer_alert(); last_buzzer_time = now;
                            first_run_buzzer = false; fired = true;
                        }
                        // Check gauge+number center alarm: min[1][1]/buzzer[1][1]=low, max[1][2]/buzzer[1][2]=high
                        if (!fired && screen_configs[s].display_type == DISPLAY_TYPE_GAUGE_NUMBER) {
                            String cpath = String(screen_configs[s].gauge_num_center_path);
                            if (cpath.length() > 0) {
                                float cv = get_sensor_value_by_path(cpath);
                                if (!isnan(cv)) {
                                    bool lt = screen_configs[s].buzzer[1][1] && (cv < screen_configs[s].min[1][1]);
                                    bool ht = screen_configs[s].buzzer[1][2] && (cv > screen_configs[s].max[1][2]);
                                    if (lt || ht) {
                                        trigger_buzzer_alert(); last_buzzer_time = now;
                                        first_run_buzzer = false; fired = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    
    // Deferred LVGL rebuild: HTTP save handlers set this flag instead of calling
    // apply_all_screen_visuals() directly (which would race with DMA flush).
    // We consume it here, just before lv_timer_handler(), when LVGL is idle.
    //
    // IMPORTANT: DO NOT call apply_all_screen_visuals() here — that function
    // unconditionally marks ALL 5 screens for lazy-apply.  When only one
    // screen was saved we must honour the save handler's targeted flag so
    // unchanged screens are never rebuilt (each redundant rebuild leaks
    // ~500 KB of PSRAM in LVGL objects and eventually causes a crash).
    if (g_pending_visual_apply) {
        g_pending_visual_apply = false;
        int active = ui_get_current_screen() - 1; // 0-based
        Serial.printf("[LOOP] deferred apply, active screen=%d\n", active);
        Serial.flush();
        // Apply the active screen immediately if it was flagged.
        // Non-active flagged screens stay flagged; the lazy-apply in the
        // needle-update section will apply them when the user swipes over.
        if (active >= 0 && active < NUM_SCREENS && g_screens_need_apply[active]) {
            g_screens_need_apply[active] = false;
            apply_screen_visuals_for_one(active);
        }
        // If the screen on show was just set to None, move on to one that's shown
        ui_leave_disabled_screen();
        Serial.println("[LOOP] deferred apply complete");
        Serial.flush();
        // Don't resume WS here — the user is likely still editing the config
        // page and the next tab click would immediately re-pause, creating a
        // connect→disconnect→TIME_WAIT cycle that crashes the next fragment.
        // The 10-second idle watchdog below handles resuming WS after the user
        // stops accessing the config page.
    }

    // Deferred display rotation from the Device Settings page.
    if (g_pending_rotation_apply) {
        g_pending_rotation_apply = false;
        Lvgl_SetRotate180(display_rotate_180);
    }

    update_screen_backgrounds();

    Lvgl_Loop();
    if (g_full_brightness_request) {
        g_full_brightness_request = false;
        brightness_set_full();
    }
    power_key_loop();   // V4 on battery: hold the power button to switch off
    brightness_nvs_flush();

    // WS / N2K idle watchdog: resume automatically once the config page has been
    // idle for 20 seconds.  The config page sends a keepalive ping every 8s,
    // so this only fires after the user has actually closed the page.
    {
        static unsigned long last_ws_watchdog = 0;
        unsigned long now_wd = millis();
        if (now_wd - last_ws_watchdog >= 2000UL) {
            last_ws_watchdog = now_wd;
            if (g_config_page_last_seen != 0
                    && (now_wd - g_config_page_last_seen) >= 20000UL) {
                Serial.printf("[CFG] Config page closed (idle >20s, iRAM=%u), resuming\n",
                              heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
                g_config_page_last_seen = 0;
                if (is_signalk_ws_paused() && !g_signalk_ws_resume_pending)
                    resume_signalk_ws();
                resume_n2k_updates();
            }
            screen_config_nvs_sync();   // NVS copy of the screen settings, once the page has closed
        }
    }

    // Buzzer safety maintenance — V3 every 200 ms, V4 every 30 s.
    // V4: With Waveshare setup (dir=0xFF, all outputs), buzzer is controlled
    // via output register bit 6 (BEE_EN).  Periodically ensure it's LOW.
    // The 7" board has no buzzer, and the V3 path would rewrite the expander
    // every 200 ms (bit 5 is CAN_SEL here), so it's left out.
#if !defined(BOARD_WAVESHARE_7INCH)
    {
        static unsigned long last_buz_maintain = 0;
        unsigned long now_m = millis();
        if (is_board_v4()) {
            // V4: unconditional write every 30 s (skip first 3 s to avoid startup beep)
            if (now_m > 3000 && (now_m - last_buz_maintain >= 30000)) {
                last_buz_maintain = now_m;
                Set_EXIO(PIN_BEE_EN, Low);
            }
        } else {
            if (now_m - last_buz_maintain >= 200) {
                last_buz_maintain = now_m;
                Set_EXIOS(Read_EXIOS(exio_output_reg()) & (uint8_t)~(1 << (EXIO_PIN6 - 1)));
                Mode_EXIOS(0x00);
            }
        }
    }
#endif

    // Small delay to prevent excessive loop iterations
    delay(1);
    yield();
}
