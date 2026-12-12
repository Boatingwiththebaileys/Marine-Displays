#include "ui_Settings.h"
#include "ui.h"
#include "Display_ST7701.h"
#include "TCA9554PWR.h"  // For buzzer control
#include <WiFi.h>

#include "network_setup.h"
#include "imu_i2c.h"            // imu_active
#include "imu_calibration.h"    // the calibration rows
#include "stw_calibration.h"
#include "stw_cal_screen.h"
#include "unit_convert.h"

#include <Preferences.h>

static uint8_t v4_slider_to_pwm(uint16_t slider_val);

extern lv_obj_t *ui_Screen1;  // Reference to main screen
extern lv_obj_t *ui_Screen2;
extern lv_obj_t *ui_Screen3;
extern lv_obj_t *ui_Screen4;
extern lv_obj_t *ui_Screen5;

// Get current screen number (1-5)
extern "C" int ui_get_current_screen(void);

// Track which screen opened settings so we can return to it
int previous_screen_before_settings = 1;

lv_obj_t *ui_Settings = NULL;
lv_obj_t *ui_SettingsPanel = NULL;
lv_obj_t *ui_IPLabel = NULL;
lv_obj_t *ui_APCredsLabel = NULL;
lv_obj_t *ui_RSSITitle = NULL;
lv_obj_t *ui_RSSILabel = NULL;
lv_obj_t *ui_RSSIBar = NULL;
lv_obj_t *ui_BackButton = NULL;
lv_obj_t *ui_AutoScrollDrop = NULL;
lv_obj_t *ui_AutoScrollLabel = NULL;
static lv_obj_t *ui_ScreenOffDrop = NULL;
static lv_obj_t *ui_ScreenOffLabel = NULL;
static lv_obj_t *ui_RotateSwitch = NULL;

// Timer to periodically sync settings with values (in case web page changes them)
static lv_timer_t *settings_refresh_timer = NULL;

// Brightness level: 0=Normal, 1=Dim, 2=Night, 3=Night+
uint8_t brightness_level = 0;
static lv_obj_t *night_overlays[6] = {NULL}; // 0-4 = Screen1-5, 5 = Settings
static lv_obj_t *ui_BrightnessDrop = NULL;
static lv_obj_t *ui_BrightnessLevelLabel = NULL;
static lv_obj_t *ui_BrightnessSliderWidget = NULL;  // brightness slider (both V3 and V4)
static lv_obj_t *ui_BrightnessPctLabel = NULL;       // value label (V4: %, V3: mode name)


// Update IP address and RSSI when screen is shown
extern "C" void update_ip_address(void)
{
    bool connected = (WiFi.status() == WL_CONNECTED);
    IPAddress apIP = WiFi.softAPIP();
    bool in_ap_mode = !connected && apIP != INADDR_NONE && apIP != IPAddress(0, 0, 0, 0);

    if (ui_IPLabel != NULL) {
        if (connected) {
            String ip = WiFi.localIP().toString();
            lv_label_set_text(ui_IPLabel, ip.c_str());
            lv_obj_set_style_text_color(ui_IPLabel, lv_color_hex(0x00FF00), 0);
        } else if (in_ap_mode) {
            String apStr = "AP: " + apIP.toString();
            lv_label_set_text(ui_IPLabel, apStr.c_str());
            lv_obj_set_style_text_color(ui_IPLabel, lv_color_hex(0xFFAA00), 0);
        } else {
            lv_label_set_text(ui_IPLabel, "Not Connected");
            lv_obj_set_style_text_color(ui_IPLabel, lv_color_hex(0x808080), 0);
        }
    }

    // In AP mode: show SSID/password, hide RSSI. When connected: show RSSI, hide creds.
    if (ui_APCredsLabel != NULL) {
        if (in_ap_mode) {
            lv_label_set_text(ui_APCredsLabel, "SSID: ESP32-7inchDisplay\nPass: 12345678");
            lv_obj_clear_flag(ui_APCredsLabel, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(ui_APCredsLabel, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (ui_RSSIBar != NULL) {
        if (in_ap_mode) lv_obj_add_flag(ui_RSSIBar, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_clear_flag(ui_RSSIBar, LV_OBJ_FLAG_HIDDEN);
    }
    if (ui_RSSITitle != NULL) {
        if (in_ap_mode) lv_obj_add_flag(ui_RSSITitle, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_clear_flag(ui_RSSITitle, LV_OBJ_FLAG_HIDDEN);
    }
    if (ui_RSSILabel != NULL) {
        if (in_ap_mode) {
            lv_obj_add_flag(ui_RSSILabel, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_clear_flag(ui_RSSILabel, LV_OBJ_FLAG_HIDDEN);
            if (connected) {
            int rssi = WiFi.RSSI();
            int pct = constrain(2 * (rssi + 100), 0, 100);
            lv_bar_set_value(ui_RSSIBar, pct, LV_ANIM_ON);
            // Color the bar based on signal quality
            lv_color_t bar_color;
            if (pct > 60) bar_color = lv_color_hex(0x22AA22);
            else if (pct > 30) bar_color = lv_color_hex(0xDDAA22);
            else bar_color = lv_color_hex(0xDD2222);
            lv_obj_set_style_bg_color(ui_RSSIBar, bar_color, LV_PART_INDICATOR);
            char buf[24];
            snprintf(buf, sizeof(buf), "%d dBm (%d%%)", rssi, pct);
            lv_label_set_text(ui_RSSILabel, buf);
            lv_obj_set_style_text_color(ui_RSSILabel, bar_color, 0);
        } else {
            lv_bar_set_value(ui_RSSIBar, 0, LV_ANIM_OFF);
            lv_obj_set_style_bg_color(ui_RSSIBar, lv_color_hex(0x808080), LV_PART_INDICATOR);
            lv_label_set_text(ui_RSSILabel, "No Signal");
            lv_obj_set_style_text_color(ui_RSSILabel, lv_color_hex(0x808080), 0);
        }
        }
    }
}

// ── Layout ───────────────────────────────────────────────────────────────
// Two columns: the settings on the left, the calibrations on the right.
// Positions are in pixels from the left edge and, for rows, down to the
// middle of the row.
static const int SET_LABEL_X = 24, SET_CTRL_X = 150;            // left column
static const int SET_ROW_Y[] = {82, 138, 194, 250, 306, 362};   // IP, signal, scroll, sleep, rotate, brightness
static const int CAL_DOT_X = 424, CAL_BTN_X = 462, CAL_BTN_W = 150, CAL_INFO_X = 626;
static const int CAL_ROW_Y[] = {104, 214, 324};                 // level, compass, water speed

static void place(lv_obj_t *o, int x, int row_y)
{
    lv_obj_align(o, LV_ALIGN_LEFT_MID, x, row_y - SCREEN_HEIGHT / 2);
}

// ── Calibrations, in the right-hand column ──────────────────────────────
// A row each: an indicator, the button that starts it (the guided steps are
// shown full-screen by imu_cal_screen.cpp and stw_cal_screen.cpp), its state
// and the present reading. The state is always in words too: the night
// modes tint everything red, and not everyone can tell red from green.
enum CalLight : uint8_t {
    CAL_GREY,       // nothing to calibrate: no sensor, or nothing received
    CAL_RED,        // not calibrated
    CAL_AMBER,      // calibrated, but not in use or could be better
    CAL_GREEN,      // calibrated and in use
};
struct CalRow { lv_obj_t *dot, *btn, *state, *info; };
static CalRow ui_CalLevel, ui_CalCompass, ui_CalSpeed;

static void set_text_if_changed(lv_obj_t *label, const char *s)
{
    if (strcmp(lv_label_get_text(label), s) != 0) lv_label_set_text(label, s);
}

static void cal_row_build(lv_obj_t *parent, CalRow &r, int row_y, const char *text, lv_event_cb_t cb)
{
    r.dot = lv_obj_create(parent);
    lv_obj_remove_style_all(r.dot);
    lv_obj_set_size(r.dot, 24, 24);
    lv_obj_set_style_radius(r.dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(r.dot, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(r.dot, 2, 0);
    lv_obj_set_style_border_color(r.dot, lv_color_hex(0x707070), 0);
    lv_obj_clear_flag(r.dot, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);   // swipes go to the panel
    place(r.dot, CAL_DOT_X, row_y);

    r.btn = lv_btn_create(parent);
    lv_obj_set_size(r.btn, CAL_BTN_W, 56);
    lv_obj_set_style_bg_color(r.btn, lv_color_hex(0x1E7CF0), 0);
    lv_obj_set_style_bg_color(r.btn, lv_color_hex(0x404040), LV_STATE_DISABLED);
    lv_obj_add_event_cb(r.btn, cb, LV_EVENT_CLICKED, NULL);
    place(r.btn, CAL_BTN_X, row_y);
    lv_obj_t *l = lv_label_create(r.btn);
    lv_label_set_text(l, text);
    lv_obj_center(l);

    r.state = lv_label_create(parent);
    lv_label_set_text(r.state, "");
    lv_obj_set_style_text_color(r.state, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(r.state, LV_ALIGN_TOP_LEFT, CAL_INFO_X, row_y - 28);
    r.info = lv_label_create(parent);
    lv_label_set_text(r.info, "");
    lv_obj_set_style_text_color(r.info, lv_color_hex(0xB0B0B0), 0);
    lv_obj_align(r.info, LV_ALIGN_TOP_LEFT, CAL_INFO_X, row_y - 8);
}

static void cal_row_show(CalRow &r, CalLight light, bool can_start, const char *state, const char *info)
{
    static const uint32_t COLORS[] = {0x505050, 0xE53935, 0xFFB300, 0x2EBD4E};
    const lv_color_t c = lv_color_hex(COLORS[light]);
    if (lv_obj_get_style_bg_color(r.dot, 0).full != c.full) lv_obj_set_style_bg_color(r.dot, c, 0);
    if (can_start == lv_obj_has_state(r.btn, LV_STATE_DISABLED)) {
        if (can_start) lv_obj_clear_state(r.btn, LV_STATE_DISABLED);
        else lv_obj_add_state(r.btn, LV_STATE_DISABLED);
    }
    set_text_if_changed(r.state, state);
    set_text_if_changed(r.info, info);
}

static void cal_update_imu(void)
{
    if (!imu_active()) {
        const bool missing = imu_source() != IMU_SRC_NONE;
        const char *state = missing ? "Sensor not found" : "No motion sensor";
        const char *info = missing ? "Check its wiring" : "Choose one on the\nData Setup page";
        cal_row_show(ui_CalLevel, CAL_GREY, false, state, info);
        cal_row_show(ui_CalCompass, CAL_GREY, false, state, info);
        return;
    }
    const ImuAttitude a = imu_ahrs_get();
    char b[64];
    b[0] = '\0';
    if (!isnan(a.pitch_rad) && !isnan(a.roll_rad))
        snprintf(b, sizeof(b), "Pitch %.1f\xC2\xB0\nRoll %.1f\xC2\xB0", a.pitch_rad * RAD_TO_DEG, a.roll_rad * RAD_TO_DEG);
    const bool level = imu_cal_level_saved();
    cal_row_show(ui_CalLevel, level ? CAL_GREEN : CAL_RED, true, level ? "Calibrated" : "Not calibrated", b);

    ImuCalView v;
    imu_cal_view(&v);
    b[0] = '\0';
    if (!isnan(a.heading_deg)) snprintf(b, sizeof(b), "Heading %03d\xC2\xB0 M", (int)lroundf(a.heading_deg) % 360);
    if (!v.compass_saved) {
        cal_row_show(ui_CalCompass, CAL_RED, true, "Not calibrated", b);
    } else {                                        // same limits as the calibration's own check
        const bool good = v.compass_err_pct < 3, fair = v.compass_err_pct < 6;
        cal_row_show(ui_CalCompass, good ? CAL_GREEN : CAL_AMBER, true,
                     good ? "Calibrated" : fair ? "Calibrated: fair fit" : "Calibrated: poor fit", b);
    }
}

// The button always works here: points can be entered without a sensor
static void cal_update_speed(void)
{
    const StwCurve c = stw_cal_saved();
    const StwLive live = stw_cal_live();
    char b[64] = "";
    if (!isnan(live.raw)) {
        const char *u = speed_unit_label();
        if (c.n && c.on)
            snprintf(b, sizeof(b), "Sensor %.1f %s\nShown %.1f %s", convert_speed(live.raw), u,
                     convert_speed(stw_curve_eval(c, live.raw)), u);
        else snprintf(b, sizeof(b), "Sensor %.1f %s", convert_speed(live.raw), u);
    } else {
        snprintf(b, sizeof(b), "No water speed\nreceived (0183)");
    }
    if (c.n == 0) {
        const bool heard = stw_cal_available();
        cal_row_show(ui_CalSpeed, heard ? CAL_RED : CAL_GREY, true, "Not calibrated", b);
    } else if (!c.on) {
        cal_row_show(ui_CalSpeed, CAL_AMBER, true, "Switched off", b);
    } else {
        char s[32];
        snprintf(s, sizeof(s), "Calibrated: %d point%s", c.n, c.n == 1 ? "" : "s");
        cal_row_show(ui_CalSpeed, c.n == 1 ? CAL_AMBER : CAL_GREEN, true, s, b);   // one point can't make a curve
    }
}

static void cal_update(void)
{
    if (!ui_CalSpeed.dot) return;
    cal_update_imu();
    cal_update_speed();
}

static void cal_build(lv_obj_t *parent)
{
    cal_row_build(parent, ui_CalLevel, CAL_ROW_Y[0], "Calibrate level", [](lv_event_t *) { imu_cal_start_level(); });
    cal_row_build(parent, ui_CalCompass, CAL_ROW_Y[1], "Calibrate compass", [](lv_event_t *) { imu_cal_start_compass(); });
    cal_row_build(parent, ui_CalSpeed, CAL_ROW_Y[2], "Calibrate speed", [](lv_event_t *) { stw_cal_screen_open(); });
    cal_update();
}

static void column_heading(lv_obj_t *parent, const char *text, int x)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(l, &inter_24, 0);
    lv_obj_align(l, LV_ALIGN_TOP_LEFT, x, 18);
}

// Update all settings dropdowns to reflect current values
// (in case they were changed via web interface while Settings screen is open)
extern "C" void update_settings_values(void)
{
    cal_update();

    // Update IP address
    update_ip_address();
    
    // Update auto-scroll dropdown
    if (ui_AutoScrollDrop != NULL) {
        extern uint16_t auto_scroll_sec;
        uint16_t sel = 0;
        if (auto_scroll_sec == 5) sel = 1;
        else if (auto_scroll_sec == 10) sel = 2;
        else if (auto_scroll_sec == 30) sel = 3;
        else if (auto_scroll_sec == 60) sel = 4;
        lv_dropdown_set_selected(ui_AutoScrollDrop, sel);
    }
    
    // Update brightness slider
    if (ui_BrightnessSliderWidget != NULL) {
        lv_slider_set_value(ui_BrightnessSliderWidget, brightness_level, LV_ANIM_OFF);
    }
    if (ui_BrightnessPctLabel != NULL) {
        if (is_board_v4()) {
            uint16_t sv = brightness_level;
            uint8_t pwm = v4_slider_to_pwm(sv);
            if (sv >= 110) {
                char buf[8];
                snprintf(buf, sizeof(buf), "%d%%", pwm);
                lv_label_set_text(ui_BrightnessPctLabel, buf);
            } else {
                char buf[12];
                snprintf(buf, sizeof(buf), "R:%d%%", pwm);
                lv_label_set_text(ui_BrightnessPctLabel, buf);
            }
        } else {
            static const char *slabels[] = {"Normal", "Dim", "Night", "Night+"};
            lv_label_set_text(ui_BrightnessPctLabel, slabels[brightness_level < 4 ? brightness_level : 0]);
        }
    }

    // Update screen off timeout dropdown
    if (ui_ScreenOffDrop != NULL) {
        uint16_t sel = 0;
        if (screen_off_timeout_min == 1) sel = 1;
        else if (screen_off_timeout_min == 5) sel = 2;
        else if (screen_off_timeout_min == 10) sel = 3;
        else if (screen_off_timeout_min == 30) sel = 4;
        lv_dropdown_set_selected(ui_ScreenOffDrop, sel);
    }

    // Update rotate switch
    if (ui_RotateSwitch != NULL) {
        if (display_rotate_180) lv_obj_add_state(ui_RotateSwitch, LV_STATE_CHECKED);
        else lv_obj_clear_state(ui_RotateSwitch, LV_STATE_CHECKED);
    }
}

// Event handler for back button (swipe up)
static void back_button_event_cb(lv_event_t *e)
{
    lv_scr_load_anim(ui_Screen1, LV_SCR_LOAD_ANIM_MOVE_TOP, 300, 0, false);
}

// Event handler for swipe up gesture - manual detection
static int16_t settings_swipe_start_x = 0;
static int16_t settings_swipe_start_y = 0;
static bool settings_swipe_in_progress = false;

static void swipe_up_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    
    if (code == LV_EVENT_PRESSED) {
        lv_point_t point;
        lv_indev_get_point(lv_indev_get_act(), &point);
        settings_swipe_start_x = point.x;
        settings_swipe_start_y = point.y;
        settings_swipe_in_progress = true;
    }
    else if (code == LV_EVENT_RELEASED && settings_swipe_in_progress) {
        lv_point_t point;
        lv_indev_get_point(lv_indev_get_act(), &point);
        int16_t end_x = point.x;
        int16_t end_y = point.y;
        
        int16_t delta_x = end_x - settings_swipe_start_x;
        int16_t delta_y = end_y - settings_swipe_start_y;
        
        // Check for upward swipe (delta_y < -50 and mostly vertical)
        if (delta_y < -50 && abs(delta_y) > abs(delta_x)) {
            // Return to the screen that was active before settings opened
            // Back to the screen Settings was opened from, unless it has
            // been set to None meanwhile (from the web page).
            int back = previous_screen_before_settings;
            if (back < 1 || back > 5 || !ui_screen_enabled(back - 1)) back = ui_first_enabled_screen();
            lv_obj_t* target_screen = ui_screen_obj(back - 1);
            lv_scr_load_anim(target_screen, LV_SCR_LOAD_ANIM_MOVE_TOP, 300, 0, false);
        }
        
        settings_swipe_in_progress = false;
    }
}

// ── Brightness overlay management ─────────────────────────────────────
// Creates a full-screen semi-transparent overlay on each screen.
// Overlays are non-clickable so touch events pass through to widgets below.
static lv_obj_t* create_night_overlay(lv_obj_t *parent) {
    lv_obj_t *overlay = lv_obj_create(parent);
    lv_obj_remove_style_all(overlay);
    lv_obj_set_size(overlay, LV_PCT(100), LV_PCT(100));   // the whole panel
    lv_obj_set_align(overlay, LV_ALIGN_CENTER);
    lv_obj_set_style_bg_color(overlay, lv_color_make(0, 0, 0), 0);
    lv_obj_set_style_bg_opa(overlay, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(overlay, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE |
                                LV_OBJ_FLAG_CLICK_FOCUSABLE | LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_flag(overlay, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_add_flag(overlay, LV_OBJ_FLAG_HIDDEN);  // hidden by default
    lv_obj_move_foreground(overlay);
    return overlay;
}

// Apply color and opacity to an overlay based on brightness level
static void apply_overlay_style(lv_obj_t *overlay, uint8_t level) {
    switch (level) {
        case 1: // Dim: dark overlay, no red tint
            lv_obj_set_style_bg_color(overlay, lv_color_make(0, 0, 0), 0);
            lv_obj_set_style_bg_opa(overlay, LV_OPA_40, 0);
            break;
        case 2: // Night: dark red
            lv_obj_set_style_bg_color(overlay, lv_color_make(40, 0, 0), 0);
            lv_obj_set_style_bg_opa(overlay, LV_OPA_60, 0);
            break;
        case 3: // Night+: darker red
            lv_obj_set_style_bg_color(overlay, lv_color_make(30, 0, 0), 0);
            lv_obj_set_style_bg_opa(overlay, LV_OPA_80, 0);
            break;
        default: // Normal: hidden
            break;
    }
}

extern "C" void night_mode_init_overlays(void) {
    lv_obj_t *screens[6] = {ui_Screen1, ui_Screen2, ui_Screen3,
                             ui_Screen4, ui_Screen5, ui_Settings};
    for (int i = 0; i < 6; i++) {
        if (screens[i] && !night_overlays[i]) {
            night_overlays[i] = create_night_overlay(screens[i]);
        }
    }
    if (brightness_level > 0) {
        set_brightness_level(brightness_level);
    }
}

// Non-linear slider-to-PWM mapping for V4.
// Quadratic curve gives more slider resolution at lower brightness.
static uint8_t v4_slider_to_pwm(uint16_t slider_val) {
    if (slider_val >= 110) {
        // Normal range: slider 110-200 -> PWM 20-100% (lower is too dark to read)
        float frac = (float)(slider_val - 110) / 90.0f;
        return (uint8_t)(20 + (int)(frac * frac * 80.0f));
    } else {
        // Red range: slider 10-109 -> PWM 20-100% (lower is too dark to read)
        float frac = (float)(slider_val - 10) / 99.0f;
        return (uint8_t)(20 + (int)(frac * frac * 80.0f));
    }
}

// Deferred NVS save for brightness — avoids dozens of flash writes while sliding
static uint8_t  g_brightness_pending = 0;
static bool     g_brightness_dirty   = false;
static uint32_t g_brightness_last_change_ms = 0;
static const uint32_t BRIGHTNESS_NVS_DEFER_MS = 1000; // save 1s after last change

// Call from loop() or an LVGL timer to flush deferred brightness save
extern "C" void brightness_nvs_flush(void) {
    if (g_brightness_dirty &&
        (millis() - g_brightness_last_change_ms) >= BRIGHTNESS_NVS_DEFER_MS) {
        g_brightness_dirty = false;
        if (is_board_v4()) {
            // Apply final PWM value directly (don't call set_brightness_level
            // which would re-dirty the flag and cause an infinite save loop)
            uint16_t sv = g_brightness_pending;
            uint8_t pwm = v4_slider_to_pwm(sv);
            extern void Set_Backlight(uint8_t Light);
            Set_Backlight(pwm);
            // Persist raw slider value (10-200) as UShort
            Preferences pn;
            if (pn.begin("settings", false)) {
                pn.putUShort("brightness_v4", (uint16_t)g_brightness_pending);
                pn.end();
            }
        } else {
            Preferences pn;
            if (pn.begin("settings", false)) {
                pn.putUChar("brightness_lv", g_brightness_pending);
                pn.end();
            }
        }
        Serial.printf("[BRIGHT] NVS saved: %d\n", g_brightness_pending);
    }
}

// Throttle V4 I2C PWM writes to avoid corrupting CH32V003 expander state
static uint32_t g_last_pwm_write_ms = 0;
static const uint32_t PWM_WRITE_MIN_INTERVAL_MS = 50;

// 5 quick taps anywhere: full brightness, normal colours (no red/night
// overlay). Saved like a slider change.
extern "C" void brightness_set_full(void) {
    if (is_board_v4()) {
        set_brightness_level(200);  // top of the slider: 100%, no red overlay
        extern void Set_Backlight(uint8_t Light);
        Set_Backlight(100);         // don't wait for the PWM write throttle
    } else {
        set_brightness_level(0);    // V3: "Normal"
    }
    Serial.println("[BRIGHT] 5 taps: full brightness");
}

extern "C" void set_brightness_level(uint8_t level) {
    brightness_level = level;
    if (is_board_v4()) {
        // V4 unified slider 10-200:
        //   200→110: PWM brightness (level-100)% with no overlay
        //   109→10:  red overlay mode, PWM = level%
        uint16_t slider_val = level; // raw slider value 10-200
        if (slider_val > 200) slider_val = 200;
        if (slider_val < 10) slider_val = 10;
        brightness_level = (uint8_t)slider_val;

        bool red_mode = (slider_val < 110);
        uint8_t pwm_pct = v4_slider_to_pwm(slider_val);

        // Apply PWM backlight (throttled)
        uint32_t now = millis();
        if ((now - g_last_pwm_write_ms) >= PWM_WRITE_MIN_INTERVAL_MS) {
            g_last_pwm_write_ms = now;
            extern void Set_Backlight(uint8_t Light);
            Set_Backlight(pwm_pct);
        }

        // Apply/remove red overlay
        if (red_mode) {
            // Overlay opacity: slider 109→10 → light to heavy red
            // Map slider_val 10-109 to opacity 30-230
            uint8_t opa = (uint8_t)(230 - ((slider_val - 10) * 200 / 99));
            for (int i = 0; i < 6; i++) {
                if (night_overlays[i]) {
                    lv_obj_set_style_bg_color(night_overlays[i], lv_color_make(40, 0, 0), 0);
                    lv_obj_set_style_bg_opa(night_overlays[i], opa, 0);
                    lv_obj_clear_flag(night_overlays[i], LV_OBJ_FLAG_HIDDEN);
                    lv_obj_move_foreground(night_overlays[i]);
                }
            }
        } else {
            // Hide red overlays
            for (int i = 0; i < 6; i++) {
                if (night_overlays[i]) {
                    lv_obj_add_flag(night_overlays[i], LV_OBJ_FLAG_HIDDEN);
                }
            }
        }

        // Update slider widget if it exists
        if (ui_BrightnessSliderWidget) {
            lv_slider_set_value(ui_BrightnessSliderWidget, slider_val, LV_ANIM_OFF);
        }
        if (ui_BrightnessPctLabel) {
            if (!red_mode) {
                char buf[8];
                snprintf(buf, sizeof(buf), "%d%%", pwm_pct);
                lv_label_set_text(ui_BrightnessPctLabel, buf);
            } else {
                char buf[12];
                snprintf(buf, sizeof(buf), "R:%d%%", pwm_pct);
                lv_label_set_text(ui_BrightnessPctLabel, buf);
            }
        }
        // Defer NVS persist
        g_brightness_pending = brightness_level;
        g_brightness_dirty = true;
        g_brightness_last_change_ms = millis();
    } else {
        // V3: use overlay-based 4-step dimming (level 0-3)
        if (level > 3) level = 0;
        brightness_level = level;
        for (int i = 0; i < 6; i++) {
            if (night_overlays[i]) {
                if (level > 0) {
                    apply_overlay_style(night_overlays[i], level);
                    lv_obj_clear_flag(night_overlays[i], LV_OBJ_FLAG_HIDDEN);
                } else {
                    lv_obj_add_flag(night_overlays[i], LV_OBJ_FLAG_HIDDEN);
                }
                lv_obj_move_foreground(night_overlays[i]);
            }
        }
        // Update slider widget if it exists
        if (ui_BrightnessSliderWidget) {
            lv_slider_set_value(ui_BrightnessSliderWidget, level, LV_ANIM_OFF);
        }
        if (ui_BrightnessPctLabel) {
            static const char *slabels[] = {"Normal", "Dim", "Night", "Night+"};
            lv_label_set_text(ui_BrightnessPctLabel, slabels[level < 4 ? level : 0]);
        }
        // V3 has only 4 positions so NVS write is fine immediately
        Preferences pn;
        if (pn.begin("settings", false)) {
            pn.putUChar("brightness_lv", level);
            pn.end();
        }
        static const char *labels[] = {"Normal", "Dim", "Night", "Night+"};
        Serial.printf("[BRIGHT] Brightness: %s\n", labels[level < 4 ? level : 0]);
    }
}

extern "C" void ui_Settings_screen_init(void)
{
    ui_Settings = lv_obj_create(NULL);
    lv_obj_clear_flag(ui_Settings, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(ui_Settings, lv_color_hex(0x000000), 0);
    
    // Add swipe detection to background (won't interfere with child widgets)
    lv_obj_add_event_cb(ui_Settings, swipe_up_event_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(ui_Settings, swipe_up_event_cb, LV_EVENT_PRESSING, NULL);
    lv_obj_add_event_cb(ui_Settings, swipe_up_event_cb, LV_EVENT_RELEASED, NULL);
    
    // Update all settings values when screen loads (to sync with any web changes)
    lv_obj_add_event_cb(ui_Settings, [](lv_event_t *e) {
        update_settings_values();
        // Start periodic refresh timer (every 2 seconds) while Settings screen is visible
        if (settings_refresh_timer == NULL) {
            settings_refresh_timer = lv_timer_create([](lv_timer_t *t) {
                update_settings_values();
            }, 2000, NULL);
        }
    }, LV_EVENT_SCREEN_LOADED, NULL);
    
    // Stop refresh timer when leaving Settings screen
    lv_obj_add_event_cb(ui_Settings, [](lv_event_t *e) {
        if (settings_refresh_timer != NULL) {
            lv_timer_del(settings_refresh_timer);
            settings_refresh_timer = NULL;
        }
    }, LV_EVENT_SCREEN_UNLOADED, NULL);
    
    printf("Settings swipe events registered\n");
    
    ui_SettingsPanel = lv_obj_create(ui_Settings);
    lv_obj_set_width(ui_SettingsPanel, LV_PCT(100));
    lv_obj_set_height(ui_SettingsPanel, LV_PCT(100));
    lv_obj_set_align(ui_SettingsPanel, LV_ALIGN_CENTER);
    lv_obj_clear_flag(ui_SettingsPanel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(ui_SettingsPanel, lv_color_hex(0x1A1A1A), 0);
    lv_obj_set_style_border_width(ui_SettingsPanel, 0, 0);
    lv_obj_set_style_radius(ui_SettingsPanel, 0, 0);  // Sharp corners (no rounding)
    lv_obj_set_style_pad_all(ui_SettingsPanel, 0, 0);
    
    // Add swipe detection to panel as well
    lv_obj_add_event_cb(ui_SettingsPanel, swipe_up_event_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(ui_SettingsPanel, swipe_up_event_cb, LV_EVENT_PRESSING, NULL);
    lv_obj_add_event_cb(ui_SettingsPanel, swipe_up_event_cb, LV_EVENT_RELEASED, NULL);
    
    column_heading(ui_SettingsPanel, "SETTINGS", SET_LABEL_X);
    column_heading(ui_SettingsPanel, "CALIBRATION", CAL_DOT_X);
    lv_obj_t *divider = lv_obj_create(ui_SettingsPanel);
    lv_obj_remove_style_all(divider);
    lv_obj_set_size(divider, 1, 404);
    lv_obj_set_style_bg_color(divider, lv_color_hex(0x505050), 0);
    lv_obj_set_style_bg_opa(divider, LV_OPA_COVER, 0);
    lv_obj_clear_flag(divider, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(divider, LV_ALIGN_TOP_LEFT, 402, 22);

    // IP Address label title
    lv_obj_t *ip_title = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(ip_title, "IP Address:");
    lv_obj_set_style_text_color(ip_title, lv_color_hex(0xFFFFFF), 0);
    place(ip_title, SET_LABEL_X, SET_ROW_Y[0]);
    
    // IP Address value
    ui_IPLabel = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(ui_IPLabel, "Checking...");
    lv_obj_set_style_text_color(ui_IPLabel, lv_color_hex(0x00FF00), 0);
    place(ui_IPLabel, SET_CTRL_X, SET_ROW_Y[0]);

    // AP credentials label (shown instead of RSSI when in AP mode)
    ui_APCredsLabel = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(ui_APCredsLabel, "SSID: ESP32-7inchDisplay\nPass: 12345678");
    lv_obj_set_style_text_color(ui_APCredsLabel, lv_color_hex(0xFFAA00), 0);
    lv_obj_set_style_text_font(ui_APCredsLabel, &lv_font_montserrat_14, 0);
    place(ui_APCredsLabel, SET_LABEL_X, SET_ROW_Y[1]);
    lv_label_set_long_mode(ui_APCredsLabel, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(ui_APCredsLabel, 360);
    lv_obj_add_flag(ui_APCredsLabel, LV_OBJ_FLAG_HIDDEN);
    
    // WiFi Signal Strength row
    ui_RSSITitle = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(ui_RSSITitle, "WiFi Signal:");
    lv_obj_set_style_text_color(ui_RSSITitle, lv_color_hex(0xFFFFFF), 0);
    place(ui_RSSITitle, SET_LABEL_X, SET_ROW_Y[1]);
    
    // RSSI bar
    ui_RSSIBar = lv_bar_create(ui_SettingsPanel);
    lv_obj_set_width(ui_RSSIBar, 110);
    lv_obj_set_height(ui_RSSIBar, 14);
    place(ui_RSSIBar, SET_CTRL_X, SET_ROW_Y[1]);
    lv_bar_set_range(ui_RSSIBar, 0, 100);
    lv_bar_set_value(ui_RSSIBar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(ui_RSSIBar, lv_color_hex(0x333333), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_RSSIBar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(ui_RSSIBar, lv_color_hex(0x22AA22), LV_PART_INDICATOR);
    lv_obj_set_style_radius(ui_RSSIBar, 4, LV_PART_MAIN);
    lv_obj_set_style_radius(ui_RSSIBar, 4, LV_PART_INDICATOR);
    
    // RSSI text label (e.g. "-65 dBm (70%)")
    ui_RSSILabel = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(ui_RSSILabel, "--");
    lv_obj_set_style_text_color(ui_RSSILabel, lv_color_hex(0x808080), 0);
    place(ui_RSSILabel, SET_CTRL_X + 122, SET_ROW_Y[1]);
    
    // Auto-scroll dropdown
    ui_AutoScrollLabel = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(ui_AutoScrollLabel, "Auto-scroll:");
    lv_obj_set_style_text_color(ui_AutoScrollLabel, lv_color_hex(0xFFFFFF), 0);
    place(ui_AutoScrollLabel, SET_LABEL_X, SET_ROW_Y[2]);

    ui_AutoScrollDrop = lv_dropdown_create(ui_SettingsPanel);
    lv_dropdown_set_options(ui_AutoScrollDrop, "Off\n5s\n10s\n30s\n60s");
    lv_obj_set_width(ui_AutoScrollDrop, 190);
    lv_obj_set_height(ui_AutoScrollDrop, 40);
    place(ui_AutoScrollDrop, SET_CTRL_X, SET_ROW_Y[2]);

    // Set current selection from persisted value
    extern uint16_t auto_scroll_sec;
    uint16_t sel = 0;
    if (auto_scroll_sec == 5) sel = 1;
    else if (auto_scroll_sec == 10) sel = 2;
    else if (auto_scroll_sec == 30) sel = 3;
    else if (auto_scroll_sec == 60) sel = 4;
    lv_dropdown_set_selected(ui_AutoScrollDrop, sel);

    // Event handler: persist and apply
    lv_obj_add_event_cb(ui_AutoScrollDrop, [](lv_event_t *e){
        lv_obj_t *dd = lv_event_get_target(e);
        uint16_t idx = lv_dropdown_get_selected(dd);
        uint16_t sec = 0;
        if (idx == 1) sec = 5;
        else if (idx == 2) sec = 10;
        else if (idx == 3) sec = 30;
        else if (idx == 4) sec = 60;
        auto_scroll_sec = sec;   // keep the web Device page in step
        // Persist to NVS
        Preferences p;
        if (p.begin("settings", false)) {
            p.putUShort("auto_scroll", sec);
            p.end();
        }
        // Apply immediately
        set_auto_scroll_interval(sec);
    }, LV_EVENT_VALUE_CHANGED, NULL);

    // Screen Off timeout dropdown
    ui_ScreenOffLabel = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(ui_ScreenOffLabel, "Screen Sleep:");
    lv_obj_set_style_text_color(ui_ScreenOffLabel, lv_color_hex(0xFFFFFF), 0);
    place(ui_ScreenOffLabel, SET_LABEL_X, SET_ROW_Y[3]);

    ui_ScreenOffDrop = lv_dropdown_create(ui_SettingsPanel);
    lv_dropdown_set_options(ui_ScreenOffDrop, "Always on\n1 min\n5 min\n10 min\n30 min");
    lv_obj_set_width(ui_ScreenOffDrop, 190);
    lv_obj_set_height(ui_ScreenOffDrop, 40);
    place(ui_ScreenOffDrop, SET_CTRL_X, SET_ROW_Y[3]);

    // Set current selection from persisted value
    {
        uint16_t so_sel = 0;
        if (screen_off_timeout_min == 1) so_sel = 1;
        else if (screen_off_timeout_min == 5) so_sel = 2;
        else if (screen_off_timeout_min == 10) so_sel = 3;
        else if (screen_off_timeout_min == 30) so_sel = 4;
        lv_dropdown_set_selected(ui_ScreenOffDrop, so_sel);
    }

    // Event handler: persist and apply screen off timeout
    lv_obj_add_event_cb(ui_ScreenOffDrop, [](lv_event_t *e){
        lv_obj_t *dd = lv_event_get_target(e);
        uint16_t idx = lv_dropdown_get_selected(dd);
        uint16_t mins = 0;
        if (idx == 1) mins = 1;
        else if (idx == 2) mins = 5;
        else if (idx == 3) mins = 10;
        else if (idx == 4) mins = 30;
        screen_off_timeout_min = mins;
        // Persist to NVS
        Preferences p;
        if (p.begin("settings", false)) {
            p.putUShort("screen_off_tmout", mins);
            p.end();
        }
        // Reset activity timer so the new timeout starts from now
        extern uint32_t g_last_activity_ms;
        g_last_activity_ms = millis();
    }, LV_EVENT_VALUE_CHANGED, NULL);

    // Rotate 180° switch (same setting as the web Device Settings page)
    lv_obj_t *rotate_label = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(rotate_label, "Rotate 180\xC2\xB0:");
    lv_obj_set_style_text_color(rotate_label, lv_color_hex(0xFFFFFF), 0);
    place(rotate_label, SET_LABEL_X, SET_ROW_Y[4]);

    ui_RotateSwitch = lv_switch_create(ui_SettingsPanel);
    lv_obj_set_width(ui_RotateSwitch, 60);
    lv_obj_set_height(ui_RotateSwitch, 30);
    place(ui_RotateSwitch, SET_CTRL_X, SET_ROW_Y[4]);
    if (display_rotate_180) lv_obj_add_state(ui_RotateSwitch, LV_STATE_CHECKED);

    // Event handler: persist, then let loop() apply the rotation. Rotating
    // from inside this callback would change the display while LVGL is still
    // processing the touch that toggled the switch.
    lv_obj_add_event_cb(ui_RotateSwitch, [](lv_event_t *e){
        lv_obj_t *sw = lv_event_get_target(e);
        bool on = lv_obj_has_state(sw, LV_STATE_CHECKED);
        if (on == display_rotate_180) return;
        display_rotate_180 = on;
        Preferences p;
        if (p.begin("settings", false)) {
            p.putBool("rotate_180", on);
            p.end();
        }
        g_pending_rotation_apply = true;
    }, LV_EVENT_VALUE_CHANGED, NULL);

    // Brightness control — V4: PWM slider (0-100%), V3: 4-step overlay dropdown
    ui_BrightnessLevelLabel = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(ui_BrightnessLevelLabel, "Brightness:");
    lv_obj_set_style_text_color(ui_BrightnessLevelLabel, lv_color_hex(0xFFFFFF), 0);
    place(ui_BrightnessLevelLabel, SET_LABEL_X, SET_ROW_Y[5]);

    ui_BrightnessSliderWidget = lv_slider_create(ui_SettingsPanel);
    lv_obj_set_width(ui_BrightnessSliderWidget, 150);
    place(ui_BrightnessSliderWidget, SET_CTRL_X + 8, SET_ROW_Y[5]);

    ui_BrightnessPctLabel = lv_label_create(ui_SettingsPanel);
    lv_obj_set_style_text_color(ui_BrightnessPctLabel, lv_color_hex(0xFFFFFF), 0);
    place(ui_BrightnessPctLabel, SET_CTRL_X + 182, SET_ROW_Y[5]);

    if (is_board_v4()) {
        // V4: unified slider 10-200
        // 200→110: normal PWM backlight 100%→10% (no overlay)
        // 109→10:  red overlay mode, PWM 100%→10%
        lv_slider_set_range(ui_BrightnessSliderWidget, 10, 200);
        {
            Preferences pnm;
            if (pnm.begin("settings", true)) {
                uint16_t stored = pnm.getUShort("brightness_v4", 200);
                if (stored > 200) stored = 200;
                if (stored < 10) stored = 10;
                brightness_level = (uint8_t)(stored > 255 ? 255 : stored);
                pnm.end();
            } else {
                brightness_level = 200;
            }
            lv_slider_set_value(ui_BrightnessSliderWidget, brightness_level, LV_ANIM_OFF);
            {
                uint8_t pwm = v4_slider_to_pwm(brightness_level);
                if (brightness_level >= 110) {
                    char buf[8];
                    snprintf(buf, sizeof(buf), "%d%%", pwm);
                    lv_label_set_text(ui_BrightnessPctLabel, buf);
                } else {
                    char buf[12];
                    snprintf(buf, sizeof(buf), "R:%d%%", pwm);
                    lv_label_set_text(ui_BrightnessPctLabel, buf);
                }
            }
        }
    } else {
        // V3: 4-position slider (Normal/Dim/Night/Night+)
        lv_slider_set_range(ui_BrightnessSliderWidget, 0, 3);
        {
            Preferences pnm;
            if (pnm.begin("settings", true)) {
                brightness_level = pnm.getUChar("brightness_lv", 0);
                if (brightness_level > 3) brightness_level = 0;
                pnm.end();
            }
            lv_slider_set_value(ui_BrightnessSliderWidget, brightness_level, LV_ANIM_OFF);
            static const char *slabels[] = {"Normal", "Dim", "Night", "Night+"};
            lv_label_set_text(ui_BrightnessPctLabel, slabels[brightness_level]);
        }
    }

    lv_obj_add_event_cb(ui_BrightnessSliderWidget, [](lv_event_t *e){
        lv_obj_t *slider = lv_event_get_target(e);
        int32_t val = lv_slider_get_value(slider);
        if (val < 0) val = 0;
        if (val > 255) val = 255;
        set_brightness_level((uint8_t)val);
    }, LV_EVENT_VALUE_CHANGED, NULL);

    cal_build(ui_SettingsPanel);

    // Instruction text
    lv_obj_t *instruction = lv_label_create(ui_SettingsPanel);
    lv_label_set_text(instruction, "Swipe up to return");
    lv_obj_set_style_text_color(instruction, lv_color_hex(0x808080), 0);
    lv_obj_set_x(instruction, 0);
    lv_obj_set_y(instruction, 218);
    lv_obj_set_align(instruction, LV_ALIGN_CENTER);

    // Set current selection from persisted value
    extern uint16_t auto_scroll_sec;
    sel = 0;
    if (auto_scroll_sec == 5) sel = 1;
    else if (auto_scroll_sec == 10) sel = 2;
    else if (auto_scroll_sec == 30) sel = 3;
    else if (auto_scroll_sec == 60) sel = 4;
    lv_dropdown_set_selected(ui_AutoScrollDrop, sel);
}