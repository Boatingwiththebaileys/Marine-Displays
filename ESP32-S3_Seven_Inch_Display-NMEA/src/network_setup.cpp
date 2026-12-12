// ...existing code...

#include "gauge_config.h"
#include "version.h"
#include "n2k_gateway.h"
#include "nmea0183.h"
#include "nmea_demo.h"
#include "ota_guard.h"
#include "ota_check.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <vector>
#include <set>
#include "network_setup.h"
#include "signalk_config.h"
#include "gauge_config.h"
#include "screen_config_c_api.h"
#include "multi_value_display.h"   // multi_value_count
#include "nmea0183_fields.h"       // NMEA 0183 fields in the dropdowns
#include "imu_i2c.h"               // I2C sensor: fields in the dropdowns, Data Setup section
#include "nav_display.h"           // nav_read_attitude (Set Level)
#include "dial_display.h"          // dial_peak_reset
#include "config_backup.h"         // /backup: save / load the whole configuration
#include "screen_sources.h"        // data sources of the Wind / AIS / Position / Anchor / Attitude screens
#include <algorithm>
#include "nmea2000_config.h"
#include "ui_Settings.h"
#include <FS.h>
#include <SPIFFS.h>
#include "SD_Card.h"   // SD_MMC -> SPI TF card shim on this board
#include <dirent.h>
#include <sys/stat.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include "attitude_display.h"

// ...existing code...

// Place fallback/error screen logic after all includes and config loads
extern "C" void show_fallback_error_screen_if_needed() {
    // A screen is considered configured if ANY of the following are non-default:
    //   - display_type != GAUGE (NUMBER/DUAL/QUAD/GRAPH/COMPASS/POSITION have no cal points)
    //   - background_path set
    //   - icon_paths set
    //   - number_path / dual_top_path / quad paths set  (NUMBER/DUAL/QUAD screens)
    //   - calibration angles set                        (GAUGE screens with custom cal)
    // Checking ONLY cal angles gives false positives for screens that use default
    // linear mapping or non-gauge display types.
    bool all_default = true;
    for (int s = 0; s < NUM_SCREENS && all_default; ++s) {
        if (screen_configs[s].display_type != 0) { all_default = false; break; }
        if (screen_configs[s].background_path[0] != '\0') { all_default = false; break; }
        if (screen_configs[s].icon_paths[0][0] != '\0') { all_default = false; break; }
        if (screen_configs[s].icon_paths[1][0] != '\0') { all_default = false; break; }
        if (screen_configs[s].number_path[0] != '\0') { all_default = false; break; }
        if (screen_configs[s].dual_top_path[0] != '\0') { all_default = false; break; }
        for (int g = 0; g < 2 && all_default; ++g) {
            for (int p = 0; p < 5; ++p) {
                if (screen_configs[s].cal[g][p].angle != 0 || screen_configs[s].cal[g][p].value != 0.0f) {
                    all_default = false; break;
                }
            }
        }
    }
    if (all_default) {
        Serial.println("[WARN] No valid config loaded. Keeping default UI (logo/settings) so setup remains accessible.");
    }
}

// ...existing code...

#include "gauge_config.h"


#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "network_setup.h"
#include "signalk_config.h"
#include "unit_convert.h"
#include "gauge_config.h"
#include "screen_config_c_api.h"
#include "LVGL_Driver.h"
#include "esp_task_wdt.h"
#include <lwip/sockets.h>   // SO_LINGER for RST-on-close (no TIME_WAIT)
#include <FS.h>
#include <SPIFFS.h>
#include "SD_Card.h"   // SD_MMC -> SPI TF card shim on this board

#include "nvs.h"
#include "nvs_flash.h"
#include <esp_err.h>
#include "esp_log.h"
#include "needle_style.h"
#include "TCA9554PWR.h"

static const char *TAG_SETUP = "network_setup";

// Close the current HTTP client connection with RST so lwIP frees the PCB
// immediately (no TIME_WAIT). Called inside handlers after the response is
// fully sent. Each save cycle opens 3 connections; without RST each PCB
// sits in TIME_WAIT for ~60 s, leaking ~150 bytes iRAM per PCB.
static inline void rst_close_client() {
    WiFiClient cl = config_server.client();
    if (cl) {
        struct linger lg = { 1, 0 };   // l_onoff=1, l_linger=0 -> RST
        setsockopt(cl.fd(), SOL_SOCKET, SO_LINGER, &lg, sizeof(lg));
        cl.stop();
    }
}

// Expose a small helper to dump loaded screen configs for debugging
void dump_screen_configs(void) {
    ESP_LOGI(TAG_SETUP, "Dumping %u screen_configs", (unsigned)NUM_SCREENS);
    size_t total_screens = NUM_SCREENS;
    for (size_t s = 0; s < total_screens; ++s) {
        ESP_LOGI(TAG_SETUP, "Screen %u: background='%s' icon_top='%s' icon_bottom='%s' show_bottom=%u", (unsigned)s,
                 screen_configs[s].background_path, screen_configs[s].icon_paths[0], screen_configs[s].icon_paths[1], (unsigned)screen_configs[s].show_bottom);
        for (int g = 0; g < 2; ++g) {
            ESP_LOGI(TAG_SETUP, "  Gauge %d:", g);
            for (int p = 0; p < 5; ++p) {
                ESP_LOGI(TAG_SETUP, "    Point %d: angle=%d value=%.3f", p+1, screen_configs[s].cal[g][p].angle, screen_configs[s].cal[g][p].value);
            }
        }
    }
}

// Returns a safe 7-char hex color string ('#RRGGBB') for use in HTML attributes.
// If the char array doesn't contain a valid hex color, returns the fallback.
static String safeColor(const char* c, const char* fallback = "#000000") {
    if (!c || c[0] != '#') return fallback;
    for (int i = 1; i <= 6; i++) {
        if (!c[i]) return fallback;
        char ch = c[i];
        if (!((ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'F') || (ch >= 'a' && ch <= 'f')))
            return fallback;
    }
    return String(c).substring(0, 7);
}

// Returns a sanitized copy of a char-array field with only printable ASCII chars.
// Prevents non-UTF-8 binary bytes from being injected into HTML responses.
static String safeStr(const char* s, size_t maxlen = 128) {
    if (!s) return "";
    size_t len = 0;
    while (len < maxlen && s[len]) len++;
    String result;
    result.reserve(len);
    for (size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c >= 0x20 && c <= 0x7E) result += (char)c;
    }
    return result;
}

// Minimal HTML style used by the configuration web pages.
// Stored as a plain const char[] so the data stays in flash (.rodata)
// instead of being heap-copied like a const String would be (~2.8 KB saved).
// Starts with the character set: the pages contain UTF-8 ("°", "—"), and
// without it browsers read them as Latin-1 ("Â°"). Every page puts this
// straight after <head>.
static const char STYLE[] PROGMEM = R"rawliteral(
<meta charset='UTF-8'>
<style>
body{font-family:Arial,Helvetica,sans-serif;background:#fff;color:#111}
.container{max-width:900px;margin:0 auto;padding:12px}
.tab-btn{background:#f4f6fa;border:1px solid #d8e0ef;border-radius:4px;padding:8px 12px;cursor:pointer}
.tab-content{border:1px solid #e6e9f2;padding:12px;border-radius:6px;background:#fff}
input[type=number]{width:90px}

/* Icon section styling */
.icon-section{display:flex;flex-direction:column;background:linear-gradient(180deg, #f7fbff, #ffffff);border:1px solid #dbe8ff;padding:10px;border-radius:6px;margin-bottom:8px;box-shadow:0 1px 0 rgba(0,0,0,0.02)}
.icon-section > .icon-row{display:flex;gap:12px;align-items:center}
.icon-section label{font-weight:600}
.icon-preview{width:48px;height:48px;border-radius:6px;background:#fff;border:1px solid #e6eefc;display:inline-block;overflow:hidden;display:flex;align-items:center;justify-content:center}
.icon-section .zone-row{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin-top:6px}
.icon-section .zone-item{min-width:150px}
.icon-section .zone-item.small{min-width:90px}
.icon-section .color-input{width:40px;height:28px;padding:0;border:0;background:transparent}
.tab-content h3{margin-top:0;color:#1f4f8b}
/* Root page helpers */
.status{background:#f1f7ff;border:1px solid #dbe8ff;padding:10px;border-radius:6px;margin-bottom:12px;color:#0b2f5a}
.root-actions{display:flex;justify-content:center;gap:12px;margin-top:8px}
/* Screens selector container */
.screens-container{background:linear-gradient(180deg,#f0f7ff,#ffffff);border:1px solid #cfe6ff;padding:10px;border-radius:8px;margin-bottom:12px;display:flex;flex-direction:column;align-items:center}
.screens-container .screens-row{display:flex;gap:8px;flex-wrap:wrap;justify-content:center}
.screens-container .screens-title{width:100%;text-align:center;margin-bottom:6px;font-weight:700;color:#0b3b6a}
/* Form helpers */
.form-row{display:flex;flex-direction:row;align-items:center;gap:8px;margin-bottom:10px}
.form-row label{width:140px;text-align:right;color:#0b3b6a}
input[type=text],input[type=password]{width:60%;padding:6px;border:1px solid #dfe9fb;border-radius:4px}
input[type=number]{width:120px;padding:6px;border:1px solid #dfe9fb;border-radius:4px}

/* Assets manager styles */
.assets-uploader{display:flex;gap:8px;align-items:center;justify-content:center;margin-bottom:12px}
.assets-uploader input[type=file]{border:1px dashed #cfe3ff;padding:6px;border-radius:4px;background:#fbfdff}
.file-table{width:100%;border-collapse:collapse;margin-top:8px}
.file-table th{background:#f4f8ff;border-bottom:1px solid #dbe8ff;padding:8px;text-align:left;color:#0b3b6a}
.file-table td{padding:8px;border-bottom:1px solid #eef6ff}
.file-actions form{display:inline;margin-right:8px}
.file-size{color:#5877a8}

/* Calibration table styles */
.table{width:auto;border-collapse:collapse;margin-bottom:8px}
.table th{background:#f4f8ff;border-bottom:1px solid #dbe8ff;padding:4px 6px;text-align:left;color:#0b3b6a;font-weight:600;font-size:0.9em}
.table td{padding:4px 6px;border-bottom:1px solid #eef6ff;white-space:nowrap}
.table td:first-child{width:35px;text-align:center}
.table td:last-child{width:65px;text-align:center}
.table input[type=number]{width:65px;padding:3px 4px;font-size:0.9em}

</style>
)rawliteral";

// Forward declaration for toggle test mode handler
void handle_toggle_test_mode();
void handle_test_gauge();
void handle_nvs_test();
void handle_set_screen();
// Device settings handlers
void handle_device_page();
void handle_save_device();
// Needle style handlers (WebUI only)
void handle_needles_page();
void handle_save_needles();
// Asset manager handlers
void handle_assets_page();
void handle_assets_upload();
void handle_assets_upload_post();
void handle_assets_delete();
// OTA firmware update handlers
void handle_ota_page();
void handle_ota_upload();
void handle_ota_post();
// Hot-update helper (apply backgrounds/icons at runtime)
extern bool apply_all_screen_visuals();

WebServer config_server(80);
Preferences preferences;

String saved_ssid = "";
String saved_password = "";
String saved_signalk_ip = "";
uint16_t saved_signalk_port = 0;
// Hostname for the device (editable via Network Setup)
String saved_hostname = "";
// Seconds to wait for the saved WiFi network at start-up before falling
// back to the setup hotspot (AP mode). Longer helps when the boat's router
// starts slower than the display; a wrong password then takes longer to
// reach setup mode.
static const uint16_t WIFI_WAIT_DEFAULT = 15, WIFI_WAIT_MIN = 15, WIFI_WAIT_MAX = 300;
uint16_t wifi_wait_sec = WIFI_WAIT_DEFAULT;
// Own ship MMSI for AIS self-filtering (0 = disabled)
String saved_own_mmsi = "";
// saved_own_mmsi as a number, for the AIS handlers on core 0: they mustn't
// read the String, which saving Device Settings rewrites on core 1.
volatile uint32_t g_own_mmsi = 0;
// 10 SignalK paths: [screen][gauge] => idx = s*2+g
String signalk_paths[NUM_SCREENS * 2];

// Custom display labels — up to 12 per screen (LABEL_SLOTS), kept in NVS and
// in /config/screen_labels12.txt.
// Slot mapping per screen (index = screen_idx * 4 + slot):
//   slot 0 — primary:   Number / Dual-top / Quad-TL / GaugeNum-center / Graph-primary
//   slot 1 — secondary: Dual-bottom / Quad-TR / Graph-secondary
//   slot 2 — tertiary:  Quad-BL
//   slot 3 — quaternary:Quad-BR
//   slots 4-7 — Hex / Octo value slots 5-8
//   Navigation: slot = its NAV_* field (0-10)
String g_custom_labels[NUM_SCREENS * LABEL_SLOTS];

// Returns the custom label for a given screen/slot, or "" if none set.
const char* get_custom_label(int screen_idx, int slot) {
    if (slot < 0 || slot >= LABEL_SLOTS) return "";
    int i = screen_idx * LABEL_SLOTS + slot;
    if (i < 0 || i >= NUM_SCREENS * LABEL_SLOTS) return "";
    return g_custom_labels[i].c_str();
}

// Labels are also kept in NVS so they survive a restart without an SD card.
// One key per screen ("s0".."s4"), the 4 slots joined by \x1f.
static const char* LABELS_NAMESPACE = "labels";

static void save_custom_labels_nvs() {
    Preferences p;
    if (!p.begin(LABELS_NAMESPACE, false)) return;
    for (int s = 0; s < NUM_SCREENS; ++s) {
        String v;
        for (int slot = 0; slot < LABEL_SLOTS; ++slot) {
            if (slot) v += '\x1f';
            v += g_custom_labels[s * LABEL_SLOTS + slot];
        }
        p.putString((String("s") + s).c_str(), v);
    }
    p.end();
}

// Returns false if labels have never been saved to NVS.
static bool load_custom_labels_nvs() {
    Preferences p;
    if (!p.begin(LABELS_NAMESPACE, true)) return false;  // never saved yet
    for (int s = 0; s < NUM_SCREENS; ++s) {
        String v = p.getString((String("s") + s).c_str(), "");
        int start = 0;
        // Older firmware saved 4 slots; the missing ones come back empty
        for (int slot = 0; slot < LABEL_SLOTS; ++slot) {
            int end = v.indexOf('\x1f', start);
            if (end < 0) end = v.length();
            g_custom_labels[s * LABEL_SLOTS + slot] = start <= (int)v.length() ? v.substring(start, end) : String();
            start = end + 1;
        }
    }
    p.end();
    return true;
}

// Escape text for a single-quoted HTML attribute value.
static String label_attr(const String& in) {
    String out;
    out.reserve(in.length() + 8);
    for (size_t i = 0; i < in.length(); ++i) {
        char c = in[i];
        if (c == '&') out += "&amp;";
        else if (c == '<') out += "&lt;";
        else if (c == '>') out += "&gt;";
        else if (c == '\'') out += "&#39;";
        else if (c == '"') out += "&quot;";
        else out += c;
    }
    return out;
}
// Auto-scroll interval in seconds (0 = off)
uint16_t auto_scroll_sec = 0;
// Screen-off timeout in minutes (0 = always on)
uint16_t screen_off_timeout_min = 0;
// Rotate the display 180° (false = normal orientation)
bool display_rotate_180 = false;
volatile bool g_pending_rotation_apply = false;
// Skip a single load of preferences when we've just saved, so the UI
// reflects the in-memory `screen_configs` we just updated instead of
// reloading possibly-stale NVS values.
static volatile bool skip_next_load_preferences = false;
// Deferred LVGL rebuild flag: set by HTTP handlers, consumed by loop().
// Never call apply_all_screen_visuals() directly from an HTTP handler —
// doing so modifies LVGL objects from handleClient() context, which races
// with the display DMA flush and corrupts heap after repeated page-builds.
volatile bool g_pending_visual_apply = false;
volatile bool g_error_screen_active = false;
volatile bool g_screens_need_apply[5] = {false, false, false, false, false};
// millis() timestamp of the last config page visit; reset to 0 after WS auto-resume.
unsigned long g_config_page_last_seen = 0;

// Asset file lists — populated once at startup by scan_sd_assets().
// Reusing these in handle_gauges_page() avoids a live SD scan during HTTP
// handling, which causes SD/WiFi DMA contention on ESP32-S3 and drops the
// SK WebSocket connection.
static std::vector<String> g_iconFiles;
static std::vector<String> g_bgFiles;

const char* web_page_style() { return STYLE; }

// Single shared HTML buffer for handle_gauges_page() and handle_gauges_screen().
// Reserved at 8192 to exceed CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL (4096),
// forcing the backing store into PSRAM and freeing ~8 KB of internal RAM.
String g_http_html_buf;
bool   g_http_html_buf_reserved = false;

// ── N2K field dropdown helper ────────────────────────────────────────
// All N2kField values the user can choose from (order = UI order).
static const N2kField n2k_all_fields[] = {
    // Engine #1
    N2K_ENGINE_RPM, N2K_ENGINE_BOOST, N2K_ENGINE_TILT_TRIM,
    N2K_OIL_PRESSURE, N2K_OIL_TEMPERATURE, N2K_COOLANT_TEMPERATURE,
    N2K_ALT_VOLTAGE, N2K_FUEL_RATE, N2K_ENGINE_HOURS,
    N2K_ENGINE_LOAD, N2K_ENGINE_TORQUE, N2K_EXHAUST_TEMPERATURE,
    // Engine #2
    N2K_ENGINE2_RPM, N2K_ENGINE2_OIL_PRESSURE, N2K_ENGINE2_OIL_TEMP,
    N2K_ENGINE2_COOLANT_TEMP, N2K_ENGINE2_ALT_VOLTAGE,
    N2K_ENGINE2_FUEL_RATE, N2K_ENGINE2_HOURS, N2K_ENGINE2_EXHAUST_TEMP,
    N2K_ENGINE2_BOOST, N2K_ENGINE2_TILT_TRIM, N2K_ENGINE2_LOAD, N2K_ENGINE2_TORQUE,
    // Transmission
    N2K_TRANS_GEAR, N2K_TRANS_OIL_PRESSURE, N2K_TRANS_OIL_TEMP,
    N2K_TRANS2_GEAR, N2K_TRANS2_OIL_PRESSURE, N2K_TRANS2_OIL_TEMP,
    // Trip
    N2K_TRIP_FUEL_USED, N2K_TRIP2_FUEL_USED, N2K_FUEL_RATE_AVG, N2K_FUEL_RATE_ECONOMY,
    // Fluid levels
    N2K_FUEL_LEVEL, N2K_FRESHWATER_LEVEL, N2K_WASTEWATER_LEVEL,
    N2K_OIL_LEVEL, N2K_BLACKWATER_LEVEL, N2K_LIVEWELL_LEVEL,
    N2K_FUEL_CAPACITY, N2K_FRESHWATER_CAPACITY,
    N2K_FUEL2_LEVEL, N2K_FUEL2_CAPACITY, N2K_FRESHWATER2_LEVEL, N2K_FRESHWATER2_CAPACITY,
    N2K_WASTEWATER2_LEVEL, N2K_BLACKWATER2_LEVEL,
    // Navigation
    N2K_HEADING, N2K_MAGNETIC_DEVIATION, N2K_MAGNETIC_VARIATION_HDG,
    N2K_RATE_OF_TURN, N2K_MAGNETIC_VARIATION,
    N2K_LATITUDE, N2K_LONGITUDE, N2K_COG, N2K_SOG,
    N2K_GNSS_ALTITUDE, N2K_GNSS_SATELLITES, N2K_GNSS_HDOP,
    N2K_XTE, N2K_WPT_DISTANCE, N2K_WPT_BEARING, N2K_WPT_VMG, N2K_ETA_TIME,
    N2K_SPEED_WATER, N2K_SPEED_GROUND,
    N2K_LOG_TOTAL, N2K_LOG_TRIP, N2K_LEEWAY,
    // Depth
    N2K_WATER_DEPTH, N2K_DEPTH_BELOW_KEEL, N2K_DEPTH_OFFSET,
    // Wind
    N2K_WIND_SPEED_APPARENT, N2K_WIND_ANGLE_APPARENT,
    N2K_WIND_SPEED_TRUE, N2K_WIND_ANGLE_TRUE, N2K_WIND_DIRECTION_TRUE, N2K_CURRENT_SET, N2K_CURRENT_DRIFT,
    // Environment
    N2K_TEMPERATURE, N2K_SEA_TEMPERATURE, N2K_TEMPERATURE_SET,
    N2K_OUTSIDE_TEMP, N2K_OUTSIDE_HUMIDITY,
    N2K_ATMOSPHERIC_PRESSURE, N2K_BAROMETRIC_PRESSURE,
    // PGN 130316 — Temperature Extended Range
    N2K_FRIDGE_TEMPERATURE, N2K_FREEZER_TEMPERATURE,
    N2K_INSIDE_TEMPERATURE, N2K_CABIN_TEMPERATURE,
    N2K_HEATING_TEMPERATURE, N2K_DEWPOINT_TEMPERATURE,
    N2K_WINDCHILL_APPARENT, N2K_WINDCHILL_THEORETICAL,
    // Attitude
    N2K_PITCH, N2K_ROLL, N2K_YAW,
    // Rudder / Trim
    N2K_RUDDER_POSITION, N2K_TRIM_TAB_PORT, N2K_TRIM_TAB_STBD,
    // Battery / Electrical
    N2K_BATTERY_VOLTAGE, N2K_BATTERY_CURRENT, N2K_BATTERY_TEMPERATURE,
    N2K_BATTERY2_VOLTAGE, N2K_BATTERY2_CURRENT, N2K_BATTERY2_TEMPERATURE,
    N2K_BATTERY_SOC, N2K_BATTERY_TIME_REMAIN, N2K_BATTERY2_SOC, N2K_BATTERY2_TIME_REMAIN,
    N2K_DC_SOURCE_VOLTAGE, N2K_DC_SOURCE_CURRENT,
    // Time
    N2K_GNSS_DATETIME, N2K_SYSTEM_TIME,
};
static const int n2k_all_fields_count = sizeof(n2k_all_fields) / sizeof(n2k_all_fields[0]);

static const char* const ALARM_HELP = "a red banner flashes over every screen, and the backlight comes on,";

// Under a value's low / high alarm limits: what they do, and their unit
static void alarm_note(String& out, const char* path) {
    const uint16_t id = data_field_id_from_stored(path);
    String unit;
    if (id) {
        const String p = String((int)id), si = data_field_unit(id);
        convert_unit(0.0f, si, p, unit);
        const int kind = data_field_angle_kind(p, si);
        if (kind == DATA_ANGLE_BEARING || kind == DATA_ANGLE_PLAIN) unit = "&deg;";
    }
    out += "<small style='color:#888'>While the value is past an enabled limit, ";
    out += ALARM_HELP;
    out += " until it's back or you tap the banner. Limits are in the units the screen shows";
    if (unit.length()) { out += " (the saved field: "; out += unit; out += ")"; }
    out += ".</small>";
}

// Build an HTML <select> for an N2K field, appending directly to `out`
// (which should be the PSRAM-backed html buffer).  This avoids allocating
// a large local String in iRAM — the old return-by-value version peaked at
// ~4096 bytes of iRAM per call and caused OOM hangs on the 2nd config page
// visit when iRAM was already low from TCP send-buffer pbufs.
// Generates a hidden input (submitted), a dropdown of known N2K fields, and a
// text input revealed when "Custom path..." is chosen.  The save handler reads
// only the hidden input (formName) so it needs no changes.  If the stored value
// is not a recognised N2K enum (e.g. a raw SK path string), it pre-selects
// "Custom path..." and pre-fills the text input.
static void n2k_select(String& out, const String& formName, const char* currentVal) {
    bool hasValue = currentVal && currentVal[0] != '\0' && strcmp(currentVal, "0") != 0;
    // Not a recognised NMEA 2000 / 0183 field: a custom path
    bool isCustom = hasValue && data_field_id_from_stored(String(currentVal)) == 0;

    // IDs for the three elements (formName is safe for HTML ids: only [A-Za-z0-9_])
    String hidId = formName + "_v";
    String selId = formName + "_s";
    String txtId = formName + "_t";

    // Stored value for hidden input and data-val attribute:
    //   - known N2K field → numeric enum string (e.g. "50")
    //   - custom path     → the raw path string
    //   - nothing         → "0"
    const char* storedVal = hasValue ? currentVal : "0";

    // Hidden input — the only element with name=formName, always submitted
    out += "<input type='hidden' name='"; out += formName;
    out += "' id='"; out += hidId;
    out += "' value='"; out += storedVal; out += "'>";

    // Dropdown — no name, no options (populated by populateN2kSelects() in JS shell).
    // data-val carries the currently stored value so JS can set the right selection.
    out += "<select id='"; out += selId;
    out += "' class='n2k-sel' data-val='"; out += storedVal; out += "'";
    out += " style='width:70%' onchange=\"(function(v){"
           "var t=document.getElementById('"; out += txtId; out += "');"
           "var h=document.getElementById('"; out += hidId; out += "');"
           "if(v==='__custom__'){t.style.display='inline-block';t.focus();}"
           "else{t.style.display='none';h.value=v;}"
           "})(this.value)\">";
    out += "</select>";

    // Text input — shown only in custom mode, updates the hidden input on every keystroke
    out += "<input type='text' id='"; out += txtId;
    out += "' placeholder='e.g. environment.wind.speedApparent'";
    out += " style='width:60%;margin-top:4px;display:";
    out += (isCustom ? "inline-block" : "none"); out += ";'";
    if (isCustom) { out += " value='"; out += currentVal; out += "'"; }
    out += " oninput=\"document.getElementById('"; out += hidId; out += "').value=this.value;\">";
}

// Overload for String-based current values (gauge signalk_paths[])
static void n2k_select(String& out, const String& formName, const String& currentVal) {
    n2k_select(out, formName, currentVal.c_str());
}

// "Data Sources" block: a field dropdown for each input of a Wind, AIS,
// Position, Anchor or Attitude screen (screen_sources.h). Saved by the
// src_<s>_<k> loop in the save handler.
static void sources_section(String& out, int s, int display_type) {
    int count;
    const SrcSlot* sl = screen_src_slots(display_type, &count);
    if (!sl) return;
    out += "<div class='icon-section' style='margin:8px 0;'><h5 style='margin:0 0 6px;'>Data Sources</h5>"
           "<div style='display:flex;gap:4px 16px;flex-wrap:wrap;'>";
    for (int k = 0; k < count; k++) {
        esp_task_wdt_reset();
        const char* cur = screen_configs[s].src_path[k];
        out += "<div style='flex:1 1 45%;min-width:260px;margin-bottom:4px;'><label>";
        out += sl[k].name; out += ": ";
        n2k_select(out, "src_" + String(s) + "_" + String(k), cur[0] ? String(cur) : String((int)sl[k].def));
        out += "</label></div>";
    }
    out += "</div></div>";
}

// "Display Label (override)" text box for label slot `slot` of screen s
// (saved by the clabel_<s>_<slot> loop in the save handler)
static void label_input(String& out, int s, int slot, const char* placeholder) {
    out += "<div style='margin-bottom:4px;'><label>Display Label (override): <input type='text' name='clabel_";
    out += s; out += "_"; out += slot; out += "' placeholder='"; out += placeholder; out += "' value='";
    out += label_attr(g_custom_labels[s * LABEL_SLOTS + slot]);
    out += "' style='width:35%;'></label></div>";
}

// "Decimals" dropdown for value slot `slot` of screen s (see value_decimals in
// screen_config_c_api.h). Saved by the vdp_<s>_<slot> loop in the save handler.
static void decimals_select(String& out, int s, int slot) {
    int cur = screen_value_decimals(&screen_configs[s], slot);
    out += "<label>Decimals: <select name='vdp_"; out += s; out += "_"; out += slot; out += "'>";
    out += "<option value='0'"; if (cur < 0) out += " selected"; out += ">Auto</option>";
    for (int d = 0; d <= VALUE_DECIMALS_MAX; d++) {
        out += "<option value='"; out += d + 1; out += "'";
        if (cur == d) out += " selected";
        out += ">"; out += d; out += "</option>";
    }
    out += "</select></label>";
}

static void scan_sd_assets() {
    g_iconFiles.clear();
    g_bgFiles.clear();
    File root = SD_MMC.open("/assets");
    if (root && root.isDirectory()) {
        File file = root.openNextFile();
        while (file) {
            String fname = file.name();
            file = root.openNextFile(); // advance before processing
            if (fname.startsWith("._") || fname.startsWith("_")) continue;
            String lname = fname;
            lname.toLowerCase();
            String fullPath = fname.startsWith("/assets/") ? fname : "/assets/" + fname;
            if (lname.endsWith(".png"))      g_iconFiles.push_back(String("S:/") + fullPath);
            else if (lname.endsWith(".bin")) g_bgFiles.push_back(String("S:/") + fullPath);
        }
    } else {
        // POSIX fallback
        DIR *d = opendir("/sdcard/assets");
        if (d) {
            struct dirent *entry;
            while ((entry = readdir(d)) != NULL) {
                const char *fname = entry->d_name;
                if (!fname || fname[0] == '.') continue;
                String sname = String(fname);
                String lname = sname; lname.toLowerCase();
                if (lname.startsWith("_")) continue;
                String fullPath = "/assets/" + sname;
                if (lname.endsWith(".png"))      g_iconFiles.push_back(String("S:/") + fullPath);
                else if (lname.endsWith(".bin")) g_bgFiles.push_back(String("S:/") + fullPath);
            }
            closedir(d);
        }
    }
    Serial.printf("[ASSET SCAN] Cached %u bg files, %u icon files\n",
                  (unsigned)g_bgFiles.size(), (unsigned)g_iconFiles.size());
}
// Namespaces used for Preferences / NVS
const char* SETTINGS_NAMESPACE = "settings";
const char* PREF_NAMESPACE = "gaugeconfig";

// Ensure ScreenConfig/screen_configs symbol visible
#include "screen_config_c_api.h"

// Expose runtime settings from other modules
extern uint8_t LCD_Backlight;
// UI control helpers (implemented in ui.c)
extern "C" int ui_get_current_screen(void);
extern "C" void ui_set_screen(int screen_num);

// One screen's settings into NVS: as one blob, else (if that's refused) in
// 128-byte parts, which load_preferences() also reads. *invalid_len is set
// if NVS refused the blob for its size.
static const size_t SCREEN_NVS_CHUNK = 128;
static bool nvs_put_screen(nvs_handle_t h, int s, bool* invalid_len) {
    char key[32];
    snprintf(key, sizeof(key), "screen%d", s);
    esp_err_t err = nvs_set_blob(h, key, &screen_configs[s], sizeof(ScreenConfig));
    if (err != ESP_OK) {
        esp_err_t erase_err = nvs_erase_key(h, key);
        Serial.printf("[NVS SAVE] nvs_erase_key('%s') -> %d\n", key, erase_err);
        if (erase_err == ESP_OK) {
            err = nvs_set_blob(h, key, &screen_configs[s], sizeof(ScreenConfig));
            Serial.printf("[NVS SAVE] Retry nvs_set_blob('%s') -> %d\n", key, err);
        }
    }
    if (err == ESP_OK) return true;
    if (err == ESP_ERR_NVS_INVALID_LENGTH && invalid_len) *invalid_len = true;
    const size_t total = sizeof(ScreenConfig);
    const int parts = (total + SCREEN_NVS_CHUNK - 1) / SCREEN_NVS_CHUNK;
    for (int part = 0; part < parts; ++part) {
        snprintf(key, sizeof(key), "screen%d.part%d", s, part);
        size_t part_sz = ((part + 1) * SCREEN_NVS_CHUNK > total) ? (total - part * SCREEN_NVS_CHUNK) : SCREEN_NVS_CHUNK;
        if (nvs_set_blob(h, key, ((uint8_t *)&screen_configs[s]) + part * SCREEN_NVS_CHUNK, part_sz) != ESP_OK)
            return false;
    }
    return true;
}

// ── NVS copy of the screen settings ──────────────────────────────────────
// Saving the screens page writes them to the SD card only (writing NVS while
// the settings pages are open has run internal RAM short). The NVS copy is
// brought up to date later, from loop(): screen_config_nvs_sync().
static volatile bool g_screens_nvs_dirty = false;
static uint32_t g_screens_nvs_dirty_ms = 0;

static void screens_nvs_mark_dirty() {
    if (!g_screens_nvs_dirty) g_screens_nvs_dirty_ms = millis();
    g_screens_nvs_dirty = true;
}

void screen_config_nvs_sync() {
    if (!g_screens_nvs_dirty) return;
    const uint32_t now = millis();
    // Once the settings pages have closed (or, if one is left open, after
    // 5 minutes), and not straight after the save
    const bool page_open = g_config_page_last_seen != 0;
    if (now - g_screens_nvs_dirty_ms < 5000) return;
    if (page_open && now - g_screens_nvs_dirty_ms < 300000UL) return;
    static uint32_t last_try = 0;
    if (last_try && now - last_try < 30000UL) return;     // after a skipped try: wait a bit
    last_try = now;
    const size_t iram = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (iram < 30000) {
        Serial.printf("[NVS SYNC] Low internal RAM (%u), trying again later\n", (unsigned)iram);
        return;
    }
    nvs_handle_t h;
    if (nvs_open(PREF_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        Serial.println("[NVS SYNC] nvs_open failed, trying again later");
        return;
    }
    // Only the screens whose NVS copy differs (spares the flash)
    ScreenConfig* cur = (ScreenConfig*)heap_caps_malloc(sizeof(ScreenConfig), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    int written = 0, failed = 0;
    for (int s = 0; s < NUM_SCREENS; ++s) {
        char key[16];
        snprintf(key, sizeof(key), "screen%d", s);
        size_t len = sizeof(ScreenConfig);
        if (cur && nvs_get_blob(h, key, cur, &len) == ESP_OK && len == sizeof(ScreenConfig) &&
            memcmp(cur, &screen_configs[s], sizeof(ScreenConfig)) == 0)
            continue;
        if (nvs_put_screen(h, s, NULL)) written++; else failed++;
        esp_task_wdt_reset();
    }
    free(cur);
    nvs_commit(h);
    nvs_close(h);
    if (failed == 0) g_screens_nvs_dirty = false;
    else last_try = now;                                   // try the rest again in 30 s
    Serial.printf("[NVS SYNC] Screen settings copied to NVS: %d written, %d unchanged, %d failed (iRAM %u -> %u)\n",
                  written, NUM_SCREENS - written - failed, failed, (unsigned)iram,
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

bool save_screen_configs_now() {
    // The SD card's copy is the one loaded at start-up
    if (SD_MMC.cardType() != CARD_NONE) {
        if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < 20 * 1024) {       // the card needs some
            Serial.println("[SAVE] Low internal RAM, screen settings not saved yet");
            return false;
        }
        const size_t total = sizeof(ScreenConfig) * NUM_SCREENS;
        if (!SD_MMC.exists("/config")) SD_MMC.mkdir("/config");
        File f = SD_MMC.open("/config/screens.bin.tmp", FILE_WRITE);
        size_t wrote = 0;
        if (f) {
            wrote = f.write((const uint8_t *)screen_configs, total);
            f.flush();
            f.close();
        }
        if (wrote == total) {
            SD_MMC.remove("/config/screens.bin");
            SD_MMC.rename("/config/screens.bin.tmp", "/config/screens.bin");
        } else {
            SD_MMC.remove("/config/screens.bin.tmp");
            Serial.printf("[SAVE] Couldn't write /config/screens.bin (%u of %u bytes), old one kept\n",
                          (unsigned)wrote, (unsigned)total);
        }
    }
    screens_nvs_mark_dirty();
    return true;
}

void save_preferences(bool skip_screen_blobs = false) {
    preferences.end();
    if (!preferences.begin(SETTINGS_NAMESPACE, false)) {
        Serial.println("[ERROR] preferences.begin failed for settings namespace");
    } else {
        preferences.putString("ssid", saved_ssid);
        preferences.putString("password", saved_password);
        preferences.putString("signalk_ip", saved_signalk_ip);
        preferences.putString("hostname", saved_hostname);
        preferences.putUShort("wifi_wait", wifi_wait_sec);
        preferences.putString("own_mmsi", saved_own_mmsi);
        preferences.putUShort("signalk_port", saved_signalk_port);
        // Persist device settings
        preferences.putUShort("brightness", (uint16_t)LCD_Backlight);
        // Save auto-scroll setting
        preferences.putUShort("auto_scroll", auto_scroll_sec);
        preferences.putUShort("data_timeout", data_timeout_sec);
        preferences.putUShort("unit_system", (uint16_t)unit_system);
        preferences.putUShort("screen_off_tmout", screen_off_timeout_min);
        preferences.putBool("rotate_180", display_rotate_180);
        for (int i = 0; i < NUM_SCREENS * 2; ++i) {
            String key = String("skpath_") + i;
            preferences.putString(key.c_str(), signalk_paths[i]);
        }
        preferences.end();
    }

    // Try to save per-screen blobs via NVS (skipped when SD writes succeeded to avoid iRAM NVS page-cache growth)
    nvs_handle_t nvs_handle;
    esp_err_t nvs_err = skip_screen_blobs ? ESP_ERR_NVS_NOT_FOUND : nvs_open(PREF_NAMESPACE, NVS_READWRITE, &nvs_handle);
    bool any_nvs_ok = skip_screen_blobs;
    bool nvs_invalid_length_detected = false;
    if (!skip_screen_blobs && nvs_err == ESP_OK) {
        bool all_ok = true;
        for (int s = 0; s < NUM_SCREENS; ++s) {
            // copy runtime calibration into screen_configs
            for (int g = 0; g < 2; ++g) for (int p = 0; p < 5; ++p) screen_configs[s].cal[g][p] = gauge_cal[s][g][p];
            if (nvs_put_screen(nvs_handle, s, &nvs_invalid_length_detected)) any_nvs_ok = true;
            else all_ok = false;
        }
        nvs_commit(nvs_handle);
        nvs_close(nvs_handle);
        if (all_ok) g_screens_nvs_dirty = false;          // the NVS copy is up to date
    } else if (!skip_screen_blobs) {
        Serial.printf("[ERROR] nvs_open failed: %d\n", nvs_err);
    }

    // If we detected systematic NVS invalid-length errors, attempt a repair
    if (nvs_invalid_length_detected) {
        const char *repair_marker = "/config/.nvs_repaired";
        if (!SD_MMC.exists(repair_marker)) {
            Serial.println("[NVS REPAIR] Detected invalid-length errors; attempting NVS repair (erase+init)");
            // Backup settings to SD
            if (!SD_MMC.exists("/config")) SD_MMC.mkdir("/config");
            File bst = SD_MMC.open("/config/nvs_backup_settings.txt", FILE_WRITE);
            if (bst) {
                bst.println(saved_ssid);
                bst.println(saved_password);
                bst.println(saved_signalk_ip);
                bst.println(String(saved_signalk_port));
                for (int i = 0; i < NUM_SCREENS * 2; ++i) bst.println(signalk_paths[i]);
                bst.flush();
                bst.close();
                Serial.println("[NVS REPAIR] Wrote /config/nvs_backup_settings.txt");
            } else {
                Serial.println("[NVS REPAIR] Failed to write settings backup to SD");
            }
            // Backup screen configs
            File bsf = SD_MMC.open("/config/nvs_backup_screens.bin", FILE_WRITE);
            if (bsf) {
                bsf.write((const uint8_t *)screen_configs, sizeof(ScreenConfig) * NUM_SCREENS);
                bsf.flush();
                bsf.close();
                Serial.println("[NVS REPAIR] Wrote /config/nvs_backup_screens.bin");
            } else {
                Serial.println("[NVS REPAIR] Failed to write screens backup to SD");
            }

            // Erase and re-init NVS
            esp_err_t erase_res = nvs_flash_erase();
            Serial.printf("[NVS REPAIR] nvs_flash_erase() -> %d\n", erase_res);
            esp_err_t init_res = nvs_flash_init();
            Serial.printf("[NVS REPAIR] nvs_flash_init() -> %d\n", init_res);

            // Retry writing Preferences and NVS blobs once
            if (init_res == ESP_OK) {
                // Restore preferences (SSID/password etc)
                if (preferences.begin(SETTINGS_NAMESPACE, false)) {
                    preferences.putString("ssid", saved_ssid);
                    preferences.putString("password", saved_password);
                    preferences.putString("signalk_ip", saved_signalk_ip);
                    preferences.putString("hostname", saved_hostname);
                    preferences.putUShort("wifi_wait", wifi_wait_sec);
                    preferences.putUShort("signalk_port", saved_signalk_port);
                    preferences.putUShort("auto_scroll", auto_scroll_sec);
                    preferences.putUShort("unit_system", (uint16_t)unit_system);
                    preferences.putUShort("screen_off_tmout", screen_off_timeout_min);
                    preferences.putUShort("data_timeout", data_timeout_sec);
                    preferences.putBool("rotate_180", display_rotate_180);
                    for (int i = 0; i < NUM_SCREENS * 2; ++i) {
                        String key = String("skpath_") + i;
                        preferences.putString(key.c_str(), signalk_paths[i]);
                    }
                    preferences.end();
                }

                nvs_handle_t nh2;
                if (nvs_open(PREF_NAMESPACE, NVS_READWRITE, &nh2) == ESP_OK) {
                    bool any_ok2 = false;
                    for (int s = 0; s < NUM_SCREENS; ++s) {
                        char key[32];
                        snprintf(key, sizeof(key), "screen%d", s);
                        esp_err_t r2 = nvs_set_blob(nh2, key, &screen_configs[s], sizeof(ScreenConfig));
                        Serial.printf("[NVS REPAIR] Retry nvs_set_blob('%s') -> %d\n", key, r2);
                        if (r2 == ESP_OK) any_ok2 = true;
                    }
                    nvs_commit(nh2);
                    nvs_close(nh2);
                    // create marker file so we don't repeat erase
                    File mf = SD_MMC.open(repair_marker, FILE_WRITE);
                    if (mf) { mf.print("1"); mf.close(); Serial.println("[NVS REPAIR] Marker written"); }
                    if (any_ok2) {
                        Serial.println("[NVS REPAIR] Repair appeared successful; proceeding");
                    } else {
                        Serial.println("[NVS REPAIR] Repair did not restore NVS blob writes");
                    }
                } else {
                    Serial.println("[NVS REPAIR] nvs_open failed after reinit");
                }
            }
        } else {
            Serial.println("[NVS REPAIR] Repair marker present; skipping erase to avoid data loss");
        }
    }

    // Write to SD only when the caller has NOT already written screens to SD.
    // When skip_screen_blobs=true, handle_save_gauges() already wrote screens.bin
    // and signalk_paths.txt atomically; a second write here doubles SD I/O and
    // blocks the loop for an extra ~200ms — the primary cause of post-save sluggishness.
    if (!skip_screen_blobs) {
        Serial.println(any_nvs_ok ? "[SD SAVE] NVS OK; also writing to SD for redundancy"
                                   : "[SD SAVE] NVS blob writes failed; saving to SD as fallback");
        if (!SD_MMC.exists("/config")) SD_MMC.mkdir("/config");
        // Batch write: all screens in one file — 3 FAT ops instead of 15
        {
            size_t total = sizeof(ScreenConfig) * NUM_SCREENS;
            File f = SD_MMC.open("/config/screens.bin.tmp", FILE_WRITE);
            if (!f) {
                Serial.println("[SD SAVE] Failed to open /config/screens.bin.tmp");
            } else {
                size_t written = f.write((const uint8_t *)screen_configs, total);
                f.flush();
                f.close();
                if (written == total) {
                    SD_MMC.remove("/config/screens.bin");
                    SD_MMC.rename("/config/screens.bin.tmp", "/config/screens.bin");
                    Serial.printf("[SD SAVE] Wrote /config/screens.bin -> %u bytes\n", (unsigned)written);
                } else {
                    SD_MMC.remove("/config/screens.bin.tmp");
                    Serial.printf("[SD SAVE] Short write /config/screens.bin -> %u/%u B, original preserved\n",
                                  (unsigned)written, (unsigned)total);
                }
            }
        } // end batch write
        if (!SD_MMC.exists("/config")) SD_MMC.mkdir("/config");
        File spf = SD_MMC.open("/config/signalk_paths.txt", FILE_WRITE);
        if (spf) {
            for (int i = 0; i < NUM_SCREENS * 2; ++i) {
                spf.println(signalk_paths[i]);
            }
            spf.flush();
            spf.close();
        } else {
            Serial.println("[SD SAVE] Failed to open /config/signalk_paths.txt for writing");
        }
    }
} // end save_preferences

// Load preferences and screen configs from NVS or SD fallback
void load_preferences() {
    // Load settings (WiFi, Signalk) from SETTINGS_NAMESPACE
    preferences.end();
    if (preferences.begin(SETTINGS_NAMESPACE, true)) {
        saved_ssid = preferences.getString("ssid", "");
        saved_password = preferences.getString("password", "");
        saved_signalk_ip = preferences.getString("signalk_ip", "openplotter.local");
        saved_signalk_port = preferences.getUShort("signalk_port", 0);
        saved_hostname = preferences.getString("hostname", "");
        wifi_wait_sec = preferences.getUShort("wifi_wait", WIFI_WAIT_DEFAULT);
        if (wifi_wait_sec < WIFI_WAIT_MIN || wifi_wait_sec > WIFI_WAIT_MAX) wifi_wait_sec = WIFI_WAIT_DEFAULT;
        saved_own_mmsi = preferences.getString("own_mmsi", "");
        g_own_mmsi = (uint32_t)saved_own_mmsi.toInt();
        // Load auto-scroll interval (seconds)
        auto_scroll_sec = preferences.getUShort("auto_scroll", 0);
        data_timeout_sec = preferences.getUShort("data_timeout", DATA_TIMEOUT_DEFAULT_SEC);
        if (data_timeout_sec > DATA_TIMEOUT_MAX_SEC) data_timeout_sec = DATA_TIMEOUT_DEFAULT_SEC;
        unit_system = (UnitSystem)preferences.getUShort("unit_system", (uint16_t)UNIT_NAUTICAL_METRIC);
        screen_off_timeout_min = preferences.getUShort("screen_off_tmout", 0);
        display_rotate_180 = preferences.getBool("rotate_180", false);
        // Load device settings
        uint16_t saved_brightness = preferences.getUShort("brightness", (uint16_t)LCD_Backlight);
        LCD_Backlight = (uint8_t)saved_brightness;
        // Apply brightness to hardware
        extern void Set_Backlight(uint8_t Light);
        Set_Backlight(LCD_Backlight);
        for (int i = 0; i < NUM_SCREENS * 2; ++i) {
            String key = String("skpath_") + i;
            signalk_paths[i] = preferences.getString(key.c_str(), "");
        }
        preferences.end();
    }
    // Fill in any missing SignalK paths from SD fallback file (per-path, not all-or-nothing)
    {
        const char *spfpath = "/config/signalk_paths.txt";
        if (SD_MMC.exists(spfpath)) {
            File spf = SD_MMC.open(spfpath, FILE_READ);
            if (spf) {
                int idx = 0;
                while (spf.available() && idx < NUM_SCREENS * 2) {
                    String line = spf.readStringUntil('\n');
                    line.trim();
                    if (signalk_paths[idx].length() == 0 && line.length() > 0) {
                        signalk_paths[idx] = line;
                        Serial.printf("[SD LOAD] Restored signalk_paths[%d] = '%s' from SD\n", idx, line.c_str());
                    }
                    idx++;
                }
                spf.close();
            }
        }
    }
    // Load custom display labels from NVS. Displays set up before labels were
    // kept in NVS only have the SD copy, so fall back to that.
    if (!load_custom_labels_nvs()) {
        // screen_labels12.txt: 12 lines per screen. Older firmware wrote
        // screen_labels8.txt (8 per screen) and screen_labels.txt (4).
        const char *lblpath = "/config/screen_labels12.txt";
        int per_screen = LABEL_SLOTS;
        if (!SD_MMC.exists(lblpath)) { lblpath = "/config/screen_labels8.txt"; per_screen = 8; }
        if (!SD_MMC.exists(lblpath)) { lblpath = "/config/screen_labels.txt"; per_screen = 4; }
        if (SD_MMC.exists(lblpath)) {
            File lf = SD_MMC.open(lblpath, FILE_READ);
            if (lf) {
                int idx = 0;
                while (lf.available() && idx < NUM_SCREENS * per_screen) {
                    String line = lf.readStringUntil('\n');
                    line.trim();
                    g_custom_labels[(idx / per_screen) * LABEL_SLOTS + idx % per_screen] = line;
                    idx++;
                }
                lf.close();
                Serial.printf("[SD LOAD] Loaded %s\n", lblpath);
            }
        }
    }
    Serial.printf("[DEBUG] Loaded settings: ssid='%s' signalk_ip='%s' port=%u\n",
                  saved_ssid.c_str(), saved_signalk_ip.c_str(), saved_signalk_port);

    // Initialize defaults
    for (int s = 0; s < NUM_SCREENS; ++s) {
        // zero screen_configs so defaults are predictable
        memset(&screen_configs[s], 0, sizeof(ScreenConfig));
        // sensible defaults for icon positions: top icon -> top (0), bottom icon -> bottom (2)
        screen_configs[s].icon_pos[0] = 0;
        screen_configs[s].icon_pos[1] = 2;
        // default to showing bottom gauge
        screen_configs[s].show_bottom = 1;
        // default to gauge display type
        screen_configs[s].display_type = DISPLAY_TYPE_GAUGE;
        // number display defaults (background uses bg_image field: empty/"Default" = default, bin path = file, "Custom Color" = color)
        strncpy(screen_configs[s].number_bg_color, "#000000", 7);
        screen_configs[s].number_font_size = 2;  // Large (96pt)
        strncpy(screen_configs[s].number_font_color, "#FFFFFF", 7);
        screen_configs[s].number_path[0] = '\0';  // Empty path
        // dual display defaults
        screen_configs[s].dual_top_path[0] = '\0';
        screen_configs[s].dual_top_font_size = 1;  // Medium (48pt)
        strncpy(screen_configs[s].dual_top_font_color, "#FFFFFF", 7);
        screen_configs[s].dual_bottom_path[0] = '\0';
        screen_configs[s].dual_bottom_font_size = 1;  // Medium (48pt)
        strncpy(screen_configs[s].dual_bottom_font_color, "#FFFFFF", 7);
        // quad display defaults
        screen_configs[s].quad_tl_path[0] = '\0';
        screen_configs[s].quad_tl_font_size = 0;  // Small (48pt)
        strncpy(screen_configs[s].quad_tl_font_color, "#FFFFFF", 7);
        screen_configs[s].quad_tr_path[0] = '\0';
        screen_configs[s].quad_tr_font_size = 0;  // Small (48pt)
        strncpy(screen_configs[s].quad_tr_font_color, "#FFFFFF", 7);
        screen_configs[s].quad_bl_path[0] = '\0';
        screen_configs[s].quad_bl_font_size = 0;  // Small (48pt)
        strncpy(screen_configs[s].quad_bl_font_color, "#FFFFFF", 7);
        screen_configs[s].quad_br_path[0] = '\0';
        screen_configs[s].quad_br_font_size = 0;  // Small (48pt)
        strncpy(screen_configs[s].quad_br_font_color, "#FFFFFF", 7);
        // gauge+number display defaults
        screen_configs[s].gauge_num_center_path[0] = '\0';
        screen_configs[s].gauge_num_center_font_size = 1;  // Medium (72pt)
        strncpy(screen_configs[s].gauge_num_center_font_color, "#FFFFFF", 7);
        // Hex / Octo value slots 5-8 (configs from older firmware keep these)
        for (int k = 0; k < MULTI_EXTRA_SLOTS; ++k) {
            screen_configs[s].multi_font_size[k] = 0;  // Small (48pt)
            strncpy(screen_configs[s].multi_font_color[k], "#FFFFFF", 7);
        }
        // Navigation screen fields
        {
            static const N2kField nav_def[NAV_FIELD_COUNT] = {
                N2K_SOG, N2K_WATER_DEPTH, N2K_HEADING,
                N2K_SPEED_WATER, N2K_COG, N2K_WIND_SPEED_APPARENT, N2K_SEA_TEMPERATURE,
                // corners of the attitude indicator
                N2K_WIND_ANGLE_APPARENT, N2K_WIND_SPEED_TRUE, N2K_RATE_OF_TURN, N2K_RUDDER_POSITION};
            for (int k = 0; k < NAV_FIELD_COUNT; ++k) {
                snprintf(nav_field_path(&screen_configs[s], k), 128, "%d", (int)nav_def[k]);
                strncpy(nav_field_color(&screen_configs[s], k), "#FFFFFF", 7);
            }
            screen_configs[s].nav_range[0] = screen_configs[s].nav_range[1] = 0.0f;
            screen_configs[s].nav_grid_spread = NAV_GRID_SPREAD_DEF;   // ground grid (off)
            screen_configs[s].nav_grid_tile = 100;
            for (int g = 0; g < 2; ++g) {           // tape graphs: off, 1 minute, green
                screen_configs[s].nav_graph_on[g] = 0;
                screen_configs[s].nav_graph_range[g] = GRAPH_TIME_1M;
                strncpy(screen_configs[s].nav_graph_color[g], "#00E040", 7);
            }
            snprintf(screen_configs[s].nav_att_path[0], sizeof(screen_configs[s].nav_att_path[0]), "%d", (int)N2K_PITCH);
            snprintf(screen_configs[s].nav_att_path[1], sizeof(screen_configs[s].nav_att_path[1]), "%d", (int)N2K_ROLL);
        }
    }

    // Try to load screen configs from NVS (PREF_NAMESPACE)
    nvs_handle_t nvs_handle;
    esp_err_t nvs_err = nvs_open(PREF_NAMESPACE, NVS_READONLY, &nvs_handle);
    const size_t CHUNK_SIZE = 128;
    if (nvs_err == ESP_OK) {
        // In PSRAM: a ScreenConfig is several KB, too big for the stack
        ScreenConfig* tmp = (ScreenConfig*)heap_caps_malloc(sizeof(ScreenConfig), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        for (int s = 0; s < NUM_SCREENS; ++s) {
            char key[32];
            snprintf(key, sizeof(key), "screen%d", s);
            size_t required = sizeof(ScreenConfig);
            esp_err_t err = tmp ? nvs_get_blob(nvs_handle, key, tmp, &required) : ESP_ERR_NO_MEM;
            // Older firmware saved a shorter ScreenConfig (without the Hex/Octo
            // or Navigation fields): take what's there, the rest keeps its defaults.
            if (err == ESP_OK && screen_config_known_size(required)) {
                memcpy(&screen_configs[s], tmp, required);
                continue;
            }
            // try chunked parts
            int parts = (sizeof(ScreenConfig) + CHUNK_SIZE - 1) / CHUNK_SIZE;
            bool got_parts = true;
            for (int part = 0; part < parts; ++part) {
                snprintf(key, sizeof(key), "screen%d.part%d", s, part);
                size_t part_sz = ((part + 1) * CHUNK_SIZE > sizeof(ScreenConfig)) ? (sizeof(ScreenConfig) - part * CHUNK_SIZE) : CHUNK_SIZE;
                esp_err_t perr = nvs_get_blob(nvs_handle, key, ((uint8_t *)&screen_configs[s]) + part * CHUNK_SIZE, &part_sz);
                if (perr != ESP_OK) {
                    got_parts = false;
                    break;
                }
            }
            if (got_parts) continue;
        }
        free(tmp);
        nvs_close(nvs_handle);
    }

    // Always prefer SD over NVS — SD is the authoritative save target.
    // NVS is only a fallback when SD is unavailable.
    bool restored_from_sd = false;

    // Try batch file first (written by current firmware)
    if (SD_MMC.exists("/config/screens.bin")) {
        File f = SD_MMC.open("/config/screens.bin", FILE_READ);
        if (f) {
            size_t total = sizeof(ScreenConfig) * NUM_SCREENS;
            // Older firmware wrote shorter records (no Hex/Octo or Navigation fields)
            size_t rec = (f.size() % NUM_SCREENS == 0 && screen_config_known_size(f.size() / NUM_SCREENS))
                         ? f.size() / NUM_SCREENS : sizeof(ScreenConfig);
            if (f.size() != rec * NUM_SCREENS) {
                Serial.printf("[SD LOAD] File size mismatch: got %u, expected %u, skipping batch read\n",
                              (unsigned)f.size(), (unsigned)total);
                f.close();
            } else {
                size_t got = 0;
                for (int s = 0; s < NUM_SCREENS; ++s)
                    got += f.read((uint8_t *)&screen_configs[s], rec);
                f.close();
                total = rec * NUM_SCREENS;
                Serial.printf("[SD LOAD] Read /config/screens.bin -> %u bytes (expected %u)\n", (unsigned)got, (unsigned)total);
                if (got == total) {
                    for (int s = 0; s < NUM_SCREENS; ++s) {
                        bool valid = true;
                        for (int g = 0; g < 2 && valid; ++g) {
                            for (int p = 0; p < 5; ++p) {
                                if (screen_configs[s].cal[g][p].angle < -360 || screen_configs[s].cal[g][p].angle > 360) {
                                    valid = false; break;
                                }
                            }
                        }
                        if (!valid) {
                            Serial.printf("[CONFIG ERROR] SD batch config for screen %d invalid, restoring defaults\n", s);
                            memset(&screen_configs[s], 0, sizeof(ScreenConfig));
                        } else {
                            restored_from_sd = true;
                        }
                    }
                }
            } // end size check
        } else {
            Serial.println("[SD LOAD] Failed to open /config/screens.bin");
        }
    }

    // Backward compat: fall back to per-screen files if batch file absent
    if (!restored_from_sd) {
        for (int s = 0; s < NUM_SCREENS; ++s) {
            char sdpath[64];
            snprintf(sdpath, sizeof(sdpath), "/config/screen%d.bin", s);
            if (SD_MMC.exists(sdpath)) {
                File f = SD_MMC.open(sdpath, FILE_READ);
                if (f) {
                    size_t got = f.read((uint8_t *)&screen_configs[s], sizeof(ScreenConfig));
                    Serial.printf("[SD LOAD] Read '%s' -> %u bytes (expected %u)\n", sdpath, (unsigned)got, (unsigned)sizeof(ScreenConfig));
                    f.close();
                    bool valid = true;
                    for (int g = 0; g < 2 && valid; ++g) {
                        for (int p = 0; p < 5; ++p) {
                            if (screen_configs[s].cal[g][p].angle < -360 || screen_configs[s].cal[g][p].angle > 360) {
                                valid = false; break;
                            }
                        }
                    }
                    if (!valid) {
                        Serial.printf("[CONFIG ERROR] SD config for screen %d invalid, restoring defaults\n", s);
                        memset(&screen_configs[s], 0, sizeof(ScreenConfig));
                    } else {
                        restored_from_sd = true;
                    }
                } else {
                    Serial.printf("[SD LOAD] Failed to open '%s', keeping NVS data for screen %d\n", sdpath, s);
                }
            } else {
                Serial.printf("[SD LOAD] No SD config for screen %d, keeping NVS data\n", s);
            }
        }
    }

    if (restored_from_sd) {
        Serial.println("[CONFIG RESTORE] Screen settings loaded from the SD card");
        // The NVS copy may be older (saves go to SD first): bring it up to
        // date shortly (screen_config_nvs_sync only writes those that differ)
        screens_nvs_mark_dirty();
    }

    // Copy loaded calibration into gauge_cal for runtime use
    // Debug: dump raw screen_configs contents (strings + small hex preview) to help diagnose missing icon paths
    for (int si = 0; si < NUM_SCREENS; ++si) {
        ESP_LOGI(TAG_SETUP, "[DUMP SC] Screen %d: icon_top='%s' icon_bottom='%s'", si,
                 screen_configs[si].icon_paths[0], screen_configs[si].icon_paths[1]);
        // Print small hex preview of the first 64 bytes
        const uint8_t *bytes = (const uint8_t *)&screen_configs[si];
        char hbuf[3*17];
        for (int i = 0; i < 16; ++i) {
            snprintf(&hbuf[i*3], 4, "%02X ", bytes[i]);
        }
        hbuf[16*3-1] = '\0';
        ESP_LOGD(TAG_SETUP, "[DUMP SC] raw[0..15]=%s", hbuf);
    }
    for (int s = 0; s < NUM_SCREENS; ++s) {
        for (int g = 0; g < 2; ++g) {
            for (int p = 0; p < 5; ++p) {
                gauge_cal[s][g][p] = screen_configs[s].cal[g][p];
            }
        }
    }

    // No automatic default icon set; keep blank unless user selects one via UI
}

// Forward declaration — generates a single screen's config HTML fragment
static void stream_screen_config(int s);

// Display type names, by DisplayType value
static const char* display_type_name(int t) {
    static const char* const names[DISPLAY_TYPE_COUNT] = {
        "Gauge", "Single Value", "Dual Value", "Quad Value", "Gauge + Value", "Graph",
        "Compass", "Position", "AIS", "Attitude", "Anchor Alarm", "Wind",
        "Hex Value", "Octo Value", "None", "Navigation", "Dial Gauge", "Dual Dial Gauge"};
    return (t >= 0 && t < DISPLAY_TYPE_COUNT) ? names[t] : "Unknown";
}
// Order of the Display Type dropdown: value screens together, None last
static const uint8_t DISPLAY_TYPE_MENU[DISPLAY_TYPE_COUNT] = {
    DISPLAY_TYPE_DIAL, DISPLAY_TYPE_DIAL2, DISPLAY_TYPE_GAUGE, DISPLAY_TYPE_NUMBER, DISPLAY_TYPE_DUAL, DISPLAY_TYPE_QUAD,
    DISPLAY_TYPE_HEX, DISPLAY_TYPE_OCTO, DISPLAY_TYPE_GAUGE_NUMBER, DISPLAY_TYPE_GRAPH,
    DISPLAY_TYPE_COMPASS, DISPLAY_TYPE_POSITION, DISPLAY_TYPE_AIS, DISPLAY_TYPE_ATTITUDE,
    DISPLAY_TYPE_NAV, DISPLAY_TYPE_ANCHOR, DISPLAY_TYPE_WIND, DISPLAY_TYPE_NONE};

// Where value slot k sits on a Quad / Hex / Octo screen of `count` values
static const char* multi_slot_place(int count, int k) {
    static const char* const quad[4] = {"top left", "top right", "bottom left", "bottom right"};
    static const char* const hex[6]  = {"top left", "top middle", "top right",
                                        "bottom left", "bottom middle", "bottom right"};
    static const char* const octo[8] = {"top, 1st from left", "top, 2nd", "top, 3rd", "top right",
                                        "bottom, 1st from left", "bottom, 2nd", "bottom, 3rd", "bottom right"};
    if (k < 0 || k >= count) return "";
    return count == 4 ? quad[k] : count == 6 ? hex[k] : octo[k];
}

void handle_gauges_page() {
    // Lightweight shell page — per-screen config is loaded on demand via AJAX
    // from /gauges/screen?s=N.  This keeps peak HTML generation under ~4 KB,
    // preventing the OOM / TCP-buffer crashes that occurred when building all
    // 5 screens' config in a single chunked response.
    skip_next_load_preferences = false;
    g_config_page_last_seen = millis();

    // Pause WS immediately — if the WS is connected and streaming data its
    // TCP receive buffers consume ~10 KB of iRAM.  Without pausing here the
    // shell response alone can drop iRAM below the threshold needed for the
    // subsequent AJAX fragment fetches, causing a crash.
    pause_signalk_ws();
    pause_n2k_updates();

    Serial.printf("[GAUGES] shell handler, iRAM=%u\n",
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    extern bool test_mode;

    esp_task_wdt_reset();
    config_server.sendHeader("Connection", "close");
    config_server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    config_server.send(200, "text/html; charset=utf-8", "");

    // Re-use the SAME static String as handle_gauges_screen() to avoid
    // holding two 4096-byte buffers permanently in iRAM.
    extern String g_http_html_buf;
    extern bool   g_http_html_buf_reserved;
    String& html = g_http_html_buf;
    if (!g_http_html_buf_reserved) {
        html.reserve(8192);  // >4096 → PSRAM via SPIRAM threshold
        g_http_html_buf_reserved = true;
    }
    html.clear();
    auto flushHtml = [&]() {
        if (html.length() > 0) {
            esp_task_wdt_reset();
            config_server.sendContent(html);
            html.clear();
            // Yield 20 ms so the lwIP task (priority 18) can process incoming
            // TCP ACKs and free send-buffer pbufs before we queue more data.
            // Without this, rapid sendContent() calls accumulate unACKed pbufs
            // in iRAM and exhaust it mid-fragment.
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    };

    // ── HTML head + CSS ──────────────────────────────────────────────
    html += "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
    html += STYLE;
    html += "<title>Gauge Setup</title></head><body><div class='container'>";
    html += "<h2>Gauge Setup</h2>";

    // Test mode toggle — AJAX, no full page reload
    html += "<div style='margin-bottom:16px;text-align:center;'>";
    html += "<button type='button' id='testModeBtn' onclick='toggleTestMode()' style='padding:8px 16px;font-size:1em;'>";
    html += (test_mode ? "Disable Test Mode" : "Enable Test Mode");
    html += "</button> ";
    html += "<span id='testModeLabel' style='font-weight:bold;color:";
    html += (test_mode ? "#388e3c;'>TEST MODE ON" : "#b71c1c;'>TEST MODE OFF");
    html += "</span></div>";
    // Form wrapper — screen content is injected inside via AJAX
    html += "<form id='calibrationForm' method='POST' action='/save-gauges' accept-charset='utf-8'>";
    html += "<input type='hidden' name='save_screen' id='save_screen' value='0'>";

    // Tab bar
    html += "<div style='margin-bottom:16px; text-align:center;'>";
    for (int s = 0; s < NUM_SCREENS; ++s) {
        html += "<button type='button' class='tab-btn' id='tabbtn_" + String(s) +
                "' onclick='showScreenTab(" + String(s) +
                ")' style='margin:0 4px;padding:8px 16px;font-size:1em;'>Screen " +
                String(s + 1) + "</button>";
    }
    html += "</div>";

    // Placeholder — filled by showScreenTab() AJAX
    html += "<div id='screen-content' style='min-height:200px;'>";
    html += "<p style='text-align:center;color:#888;padding:40px 0;'>Loading screen configuration...</p>";
    html += "</div>";

    // Apply button
    html += "<div style='text-align:center;margin-top:16px;'>";
    html += "<input type='button' id='saveBtn' value='Apply (no reboot)' onclick='ajaxSave()' style='padding:10px 24px;font-size:1.1em;'>";
    html += "</div>";
    html += "</form>";
    html += "<p style='text-align:center;'><a href='/'>Back</a></p>";
    flushHtml();
    // ── JavaScript — AJAX tab loader, save, toggle ─────────────────
    html += "<script>\n";
    html += "var NUM_SCREENS=" + String(NUM_SCREENS) + ";\n";
    html += "var currentTab=-1;\n";

    // ── N2K dropdown options — built once here, applied by populateN2kSelects() ──
    // Fragments now emit empty <select class="n2k-sel" data-val="..."> elements.
    // populateN2kSelects() fills them after each fragment is injected into the DOM,
    // eliminating 3-12 KB of repeated <option> markup from every fragment response.
    // NMEA 2000 fields by PGN number (the first in the label's "[...]"), then
    // NMEA 0183 fields by sentence, e.g. "Speed Over Ground (RMC)".
    // Sent as [group, source, [[id, label], ...]] and built into options by
    // fieldOpts(), which puts the fields that have arrived first in each group.
    html += "var FIELD_GROUPS=[";
    {
        auto pgn_of = [](N2kField f) -> long {
            const char* l = n2k_field_label(f);
            const char* b = strrchr(l, '[');
            return b ? strtol(b + 1, nullptr, 10) : 0;
        };
        std::vector<N2kField> order(n2k_all_fields, n2k_all_fields + n2k_all_fields_count);
        std::stable_sort(order.begin(), order.end(),
                         [&](N2kField a, N2kField b) { return pgn_of(a) < pgn_of(b); });
        html += "['NMEA 2000','n2k',[";
        for (N2kField f : order) {
            html += "["; html += (int)f; html += ",\"";
            html += n2k_field_label(f); html += "\"],";
        }
        html += "]],['NMEA 0183','n0183',[";
        for (int i = 0; i < n0183_field_count(); ++i) {
            const N0183FieldInfo* fi = n0183_field_at(i);
            html += "["; html += (int)fi->id; html += ",\"";
            html += fi->label; html += " ("; html += fi->sentence; html += ")\"],";
        }
        html += "]],['I2C','i2c',[";
        for (int i = 0; i < imu_field_count(); ++i) {
            const ImuFieldInfo* fi = imu_field_at(i);
            html += "["; html += (int)fi->id; html += ",\"";
            html += fi->label; html += " ("; html += imu_sensor_name(); html += ")\"],";
        }
        html += "]]];\n";
    }
    // HEARD: {demo: [sources showing demonstration data], f: {id: seconds since
    // it arrived}} from /field-ages; null until that has loaded. A field not
    // heard for FRESH seconds is shown as amber with its age, not as green.
    html += "var HEARD=null,HEARD_KEYS='',FRESH=60;\n"
            "function fieldOpts(){\n"
            "  var h='<option value=\"0\">-- None --</option>',ages=HEARD?HEARD.f:{};\n"
            "  FIELD_GROUPS.forEach(function(g){\n"
            "    var on='',off='';\n"
            "    g[2].forEach(function(f){\n"
            "      if(ages[f[0]]!==undefined)on+='<option value=\"'+f[0]+'\">&#10003; '+f[1]+'</option>';\n"
            "      else off+='<option value=\"'+f[0]+'\">'+f[1]+'</option>';\n"
            "    });\n"
            "    h+='<optgroup label=\"'+g[0]+'\">'+on+off+'</optgroup>';\n"
            "  });\n"
            "  return h+'<option value=\"__custom__\">Custom path...</option>';\n"
            "}\n"
            "var N2K_OPTS_HTML=fieldOpts();\n"
            "function agoText(s){return s<120?s+' s':s<7200?Math.round(s/60)+' min':Math.round(s/3600)+' hours';}\n"
    // The line under a field dropdown (after its custom path box)
            "function fieldHint(sel){\n"
            "  var t=sel.nextElementSibling||sel,h=t.nextElementSibling;\n"
            "  if(!h||h.className!=='field-hint'){h=document.createElement('div');h.className='field-hint';\n"
            "    h.style.cssText='font-size:0.85em;font-weight:600;margin:3px 0 6px';t.parentNode.insertBefore(h,t.nextSibling);}\n"
            "  var v=sel.value;\n"
            "  if(!HEARD||!v||v==='0'||v==='__custom__'){h.style.display='none';return;}\n"
            "  h.style.display='block';\n"
            "  var age=HEARD.f[v],src='n2k';\n"
            "  FIELD_GROUPS.forEach(function(g){g[2].forEach(function(f){if(String(f[0])===v)src=g[1];});});\n"
            "  if(age!==undefined&&age<=FRESH){\n"
            "    h.innerHTML='&#10003; '+(HEARD.demo.indexOf(src)>=0?'In the demonstration data':src==='i2c'?'Coming from the motion sensor':'On your network');\n"
            "    h.style.color='#1a7f37';\n"
            "  }else{\n"
            "    h.innerHTML='&#9888; '+(age===undefined?'Not heard yet':'Last heard '+agoText(age)+' ago');\n"
            "    h.style.color='#b26a00';\n"
            "  }\n"
            "}\n"
            "document.addEventListener('change',function(e){if(e.target.classList&&e.target.classList.contains('n2k-sel'))fieldHint(e.target);});\n"
    // Dropdowns already on the page, including the tabs not shown. The lists
    // are only rebuilt if a new field has been heard, and never the one in use.
            "function refreshFields(root,rebuild){\n"
            "  var sels=root.querySelectorAll('.n2k-sel');\n"
            "  for(var i=0;i<sels.length;i++){\n"
            "    var s=sels[i];if(!s.options.length)continue;\n"
            "    if(rebuild&&s!==document.activeElement){var v=s.value;s.innerHTML=N2K_OPTS_HTML;s.value=v;}\n"
            "    fieldHint(s);\n"
            "  }\n"
            "}\n"
    // First asked for once the page has settled (the display handles one
    // request at a time), then every 10 s so the lines stay true
            "function loadHeard(){\n"
            "  fetch('/field-ages').then(function(r){return r.json();}).then(function(d){\n"
            "    HEARD=d;\n"
            "    var keys=Object.keys(d.f).join(),rebuild=keys!==HEARD_KEYS;\n"
            "    if(rebuild){HEARD_KEYS=keys;N2K_OPTS_HTML=fieldOpts();}\n"
            "    refreshFields(document,rebuild);\n"
            "    for(var k in tabNodes)refreshFields(tabNodes[k],rebuild);\n"
            "    setTimeout(loadHeard,10000);\n"
            "  }).catch(function(){setTimeout(loadHeard,3000);});\n"
            "}\n"
            "setTimeout(loadHeard,1500);\n";

    // Populate all .n2k-sel selects within a given DOM root element.
    // Reads the data-val attribute to set the correct initial selection,
    // and handles the custom-path case (no matching enum value found).
    html += "function populateN2kSelects(root){\n";
    html += "  var sels=(root||document).querySelectorAll('.n2k-sel');\n";
    html += "  for(var i=0;i<sels.length;i++){\n";
    html += "    var sel=sels[i];\n";
    html += "    sel.innerHTML=N2K_OPTS_HTML;\n";
    html += "    var val=sel.getAttribute('data-val')||'0';\n";
    html += "    var found=false;\n";
    html += "    for(var j=0;j<sel.options.length;j++){if(sel.options[j].value===val){sel.selectedIndex=j;found=true;break;}}\n";
    html += "    var hid=document.getElementById(sel.id.replace(/_s$/,'_v'));\n";
    html += "    var txt=document.getElementById(sel.id.replace(/_s$/,'_t'));\n";
    html += "    if(!found&&val!=='0'&&val!==''){\n";
    html += "      sel.value='__custom__';\n";
    html += "      if(txt){txt.style.display='inline-block';txt.value=val;}\n";
    html += "      if(hid)hid.value=val;\n";
    html += "    }\n";
    html += "    fieldHint(sel);\n";
    html += "  }\n";
    html += "}\n";

    // ── preload generation counter — incremented on every deliberate tab click ──
    // Causes any in-flight background preload loop to abort, so the user's
    // explicit tab request is not queued behind 4 preload fetches.
    html += "var preloadGen=0;\n";

    // showScreenTab: switch display + load fragment for the chosen tab
    html += "function showScreenTab(idx){\n";
    html += "  if(idx===currentTab) return;\n";
    html += "  ++preloadGen;\n";  // cancel any running background preload
    html += "  currentTab=idx;\n";
    html += "  document.getElementById('save_screen').value=idx;\n";
    html += "  for(var s=0;s<NUM_SCREENS;s++){\n";
    html += "    var b=document.getElementById('tabbtn_'+s);\n";
    html += "    if(b) b.style.background=(s===idx?'#e3eaf6':'#f4f6fa');\n";
    html += "  }\n";
    // Always switch the physical display, even when fragment is cached
    html += "  fetch('/gauges/switch?s='+idx).catch(function(){});\n";
    html += "  parkTab();\n";
    html += "  if(unparkTab(idx))return;\n";
    html += "  loadScreenFragment(idx,-1);\n";
    html += "}\n";

    // Fragment cache: key = "idx" for stored type, "idx_type" for type override.
    // Re-visiting the same tab is instant; first visit fetches from device.
    html += "var fragmentCache={};\n";
    // Tabs already shown keep their live page content (with any edits, saved
    // or not) while another tab is open, so coming back shows them as left.
    html += "var tabNodes={};\n";
    html += "function parkTab(){\n";
    html += "  var cont=document.getElementById('screen-content');\n";
    html += "  var t=cont.getAttribute('data-tab');\n";
    html += "  if(t===null)return;\n";
    html += "  var hold=document.createDocumentFragment();\n";
    html += "  while(cont.firstChild)hold.appendChild(cont.firstChild);\n";
    html += "  tabNodes[t]=hold;\n";
    html += "  cont.removeAttribute('data-tab');\n";
    html += "}\n";
    html += "function unparkTab(idx){\n";
    html += "  var hold=tabNodes[idx];\n";
    html += "  if(!hold)return false;\n";
    html += "  delete tabNodes[idx];\n";
    html += "  var cont=document.getElementById('screen-content');\n";
    html += "  cont.innerHTML='';\n";
    html += "  cont.appendChild(hold);\n";
    html += "  cont.setAttribute('data-tab',idx);\n";
    html += "  return true;\n";
    html += "}\n";
    html += "function loadScreenFragment(idx,typeOverride,retries){\n";
    html += "  retries=retries||0;\n";
    html += "  var cont=document.getElementById('screen-content');\n";
    html += "  var ckey=(typeOverride>=0)?(idx+'_'+typeOverride):String(idx);\n";
    html += "  if(fragmentCache[ckey]){\n";
    html += "    cont.innerHTML=fragmentCache[ckey];\n";
    html += "    cont.setAttribute('data-tab',idx);\n";
    html += "    populateN2kSelects(cont);\n";  // re-populate dropdowns from cache hit
    html += "    return;\n";
    html += "  }\n";
    html += "  cont.innerHTML='<p style=\"text-align:center;color:#888;padding:40px 0;\">Loading...</p>';\n";
    html += "  var url='/gauges/screen?s='+idx;\n";
    html += "  if(typeOverride>=0)url+='&type='+typeOverride;\n";
    html += "  fetch(url)\n";
    html += "    .then(function(r){return r.text();})\n";
    html += "    .then(function(h){\n";
    html += "      fragmentCache[ckey]=h;\n";
    html += "      if(currentTab!==idx)return;\n";   // user has moved to another tab
    html += "      cont.innerHTML=h;\n";
    html += "      cont.setAttribute('data-tab',idx);\n";
    html += "      populateN2kSelects(cont);\n";  // populate dropdowns on fresh load
    // No background loading of the other tabs: each one costs ~10 KB of the
    // internal RAM WiFi needs, and on busy Signal K setups it starved the
    // connection. Tabs load when clicked.
    html += "    })\n";
    // Retry up to 3 times on network error (e.g. server still closing shell connection)
    html += "    .catch(function(e){\n";
    html += "      if(retries<3){setTimeout(function(){loadScreenFragment(idx,typeOverride,retries+1);},700);}\n";
    html += "      else{cont.innerHTML='<p style=\"color:red;text-align:center;\">Failed &ndash; '+e+'</p>';}\n";
    html += "    });\n";
    html += "}\n";
    // Preload remaining screen fragments sequentially in the background.
    // Uses a generation counter — if the user clicks a tab (incrementing preloadGen)
    // the active preload loop detects the stale generation and stops immediately.
    html += "function preloadFragments(skipIdx){\n";
    html += "  var gen=preloadGen;\n";
    html += "  var order=[];\n";
    html += "  for(var s=0;s<NUM_SCREENS;s++){if(s!==skipIdx&&!fragmentCache[String(s)])order.push(s);}\n";
    html += "  var i=0;\n";
    html += "  function next(){\n";
    html += "    if(gen!==preloadGen||i>=order.length)return;\n";  // abort if user clicked a tab
    html += "    var si=order[i++];\n";
    html += "    fetch('/gauges/screen?s='+si)\n";
    html += "      .then(function(r){return r.text();})\n";
    html += "      .then(function(h){if(!fragmentCache[String(si)])fragmentCache[String(si)]=h;setTimeout(next,600);})\n";
    html += "      .catch(function(){setTimeout(next,800);});\n";
    html += "  }\n";
    html += "  setTimeout(next,600);\n";  // wait 600ms after first fragment before preloading
    html += "}\n";

    // toggleBgImageColor: show/hide the inline Custom Color picker in the fragment
    html += "function toggleBgImageColor(screen){\n";
    html += "  var sel=document.getElementById('bg_image_'+screen);\n";
    html += "  ['number_bg_color_div_','dual_bg_color_div_','graph_bg_color_div_','pos_bg_color_div_'].forEach(function(p){\n";
    html += "    var d=document.getElementById(p+screen);\n";
    html += "    if(sel&&d)d.style.display=(sel.value==='Custom Color'?'block':'none');\n";
    html += "  });\n";
    html += "}\n";

    // initScreenTab: no-op — fragment is now type-specific, no client-side toggle needed
    html += "function initScreenTab(s){};\n";

    // dialDefaults: the Dial screen's "Use Defaults" button. Everything back
    // to the defaults (dial_config_defaults_range), keeping the data field,
    // label, decimals and, if valid, the minimum and maximum; the sectors are
    // placed in that range.
    {
        DialConfig d;
        dial_config_defaults_range(&d, 0.0f, 1.0f);     // sectors as fractions of the range
        char js[1100];
        int n = snprintf(js, sizeof(js),
            "function dialDefaults(s){"
            "var f=document.getElementById('calibrationForm');if(!f)return;"
            "var g=function(k){return f.elements[k+'_'+s];};"
            "var set=function(k,v){var e=g(k);if(!e)return;if(e.type==='checkbox')e.checked=!!v;else e.value=v;};"
            "var lo=parseFloat(g('dial_min').value),hi=parseFloat(g('dial_max').value);"
            "if(!(hi>lo)){lo=0;hi=100;set('dial_min',0);set('dial_max',100);}"
            "var r=function(x){return parseFloat((lo+x*(hi-lo)).toPrecision(4));};"
            "set('dial_amin',%d);set('dial_amax',%d);set('dial_azero','');set('dial_major',0);"
            "set('dial_minor',%d);set('dial_sdp',%d);set('dial_vsize',%d);set('dial_hub',%d);"
            "set('dial_smooth',%d);set('dial_fopa',%d);"
            "var o=%d;[1,2,4,8,16,32,64].forEach(function(b){set('dial_opt_'+b,o&b);});"
            "var c={bg:'%s',face:'%s',bezel:'%s',track:'%s',tick:'%s',needle:'%s',value:'%s',hubc:'%s'};"
            "for(var k in c)set('dial_c'+k,c[k]);",
            d.ang_min, d.ang_max, d.minor, d.scale_dp, d.value_size, d.hub_size, d.smoothing,
            d.face_opa, d.opts, d.bg_color, d.face_color, d.bezel_color, d.track_color, d.tick_color,
            d.needle_color, d.value_color, d.hub_color);
        html += String(js);
        html += "var sec=[";
        for (int k = 0; k < DIAL_SECTORS; k++) {
            snprintf(js, sizeof(js), "%s[%d,%.3f,%.3f,'%s']", k ? "," : "", (d.sector_on >> k) & 1,
                     d.sector[k].from, d.sector[k].to, d.sector[k].color);
            html += String(js);
        }
        (void)n;
        html += "];sec.forEach(function(q,k){set('dial_son_'+k,q[0]);set('dial_sbuz_'+k,0);set('dial_sfrom_'+k,r(q[1]));"
                "set('dial_sto_'+k,r(q[2]));set('dial_scol_'+k,q[3]);});"
                "}\n";
    }

    // toggleGaugeConfig — refetch fragment with new display type
    html += "function toggleGaugeConfig(screen){"
            "var sel=document.getElementById('displaytype_'+screen);"
            "if(!sel)return;"
            "loadScreenFragment(screen,parseInt(sel.value,10));"
            "}\n";

    // AJAX save — POST only the visible screen's fields
    html += "function ajaxSave(){\n";
    html += "  var btn=document.getElementById('saveBtn');\n";
    html += "  if(btn){btn.disabled=true;btn.value='Saving...';}\n";
    html += "  var form=document.getElementById('calibrationForm');\n";
    html += "  var params=new URLSearchParams(new FormData(form)).toString();\n";
    html += "  fetch('/save-gauges',{method:'POST',\n";
    html += "    headers:{'Content-Type':'application/x-www-form-urlencoded'},\n";
    html += "    body:params})\n";
    html += "  .then(function(r){return r.json();})\n";
    html += "  .then(function(j){\n";
    html += "    if(btn){btn.disabled=false;btn.value='Saved!';\n";
    html += "    setTimeout(function(){btn.value='Apply (no reboot)';},2000);}\n";
    // Invalidate cache for the saved screen so next tab visit reflects saved values
    html += "    var ct=currentTab;\n";
    html += "    for(var k in fragmentCache){if(k===String(ct)||k.indexOf(ct+'_')===0)delete fragmentCache[k];}\n";
    html += "  })\n";
    html += "  .catch(function(e){\n";
    html += "    console.error('ajaxSave error',e);\n";
    html += "    if(btn){btn.disabled=false;btn.value='Error - retry';}\n";
    html += "  });\n";
    html += "}\n";

    // Toggle test mode via AJAX
    html += "function toggleTestMode(){\n";
    html += "  fetch('/toggle-test-mode',{method:'POST'})\n";
    html += "  .then(function(r){return r.json();})\n";
    html += "  .then(function(j){\n";
    html += "    var btn=document.getElementById('testModeBtn');\n";
    html += "    var lbl=document.getElementById('testModeLabel');\n";
    html += "    if(j.test_mode){\n";
    html += "      if(btn)btn.textContent='Disable Test Mode';\n";
    html += "      if(lbl){lbl.style.color='#388e3c';lbl.textContent='TEST MODE ON';}\n";
    html += "    } else {\n";
    html += "      if(btn)btn.textContent='Enable Test Mode';\n";
    html += "      if(lbl){lbl.style.color='#b71c1c';lbl.textContent='TEST MODE OFF';}\n";
    html += "    }\n";
    html += "    var testBtns=document.querySelectorAll('button[onclick^=\"testGaugePoint\"]');\n";
    html += "    for(var i=0;i<testBtns.length;i++){\n";
    html += "      testBtns[i].disabled = !j.test_mode;\n";
    html += "      testBtns[i].style.backgroundColor = j.test_mode ? '#4a90e2' : '#cccccc';\n";
    html += "      testBtns[i].style.cursor = j.test_mode ? 'pointer' : 'not-allowed';\n";
    html += "    }\n";
    html += "  }).catch(function(e){console.error(e);});\n";
    html += "}\n";

    // Test gauge point via AJAX (used by buttons inside screen fragment)
    html += "function testGaugePoint(s,g,p){\n";
    html += "  var ai=document.querySelector('input[name=\"angle_'+s+'_'+g+'_'+p+'\"]');\n";
    html += "  var angle=ai?ai.value:'0';\n";
    html += "  fetch('/test-gauge',{method:'POST',\n";
    html += "    headers:{'Content-Type':'application/x-www-form-urlencoded'},\n";
    html += "    body:'screen='+s+'&gauge='+g+'&point='+p+'&angle='+angle})\n";
    html += "  .catch(function(e){console.error(e);});\n";
    html += "}\n";

    // Keepalive: ping every 8s so the idle watchdog doesn't resume prematurely
    html += "setInterval(function(){fetch('/gauges/ping').catch(function(){});},8000);\n";
    // Immediate resume when user navigates away or closes the page
    html += "window.addEventListener('pagehide',function(){navigator.sendBeacon('/gauges/close');});\n";
    html += "window.addEventListener('beforeunload',function(){navigator.sendBeacon('/gauges/close');});\n";

    // Load first tab on page load
    html += "document.addEventListener('DOMContentLoaded',function(){\n";
    html += "  var initial=0;\n";
    html += "  if(location.hash&&location.hash.indexOf('#tab')===0) initial=parseInt(location.hash.replace('#tab',''))||0;\n";
    html += "  showScreenTab(initial);\n";
    html += "});\n";
    html += "</script>\n";
    html += "</div></body></html>";
    flushHtml();

    esp_task_wdt_reset();
    config_server.sendContent(""); // chunked transfer terminator
    // Let lwIP transmit the queued data before sending RST, then close
    // immediately to free PCB + pbufs.  Without this the shell page's
    // ~4 KB of send-buffer pbufs stay allocated until the browser ACKs
    // them (several main-loop iterations later), fragmenting iRAM just
    // before the AJAX fragment handler runs.
    vTaskDelay(pdMS_TO_TICKS(30));
    rst_close_client();
    Serial.printf("[GAUGES] shell complete, iRAM=%u\n",
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

// ═══════════════════════════════════════════════════════════════════════════
// handle_gauges_screen — AJAX endpoint returning HTML fragment for ONE screen
// ═══════════════════════════════════════════════════════════════════════════
void handle_gauges_screen() {
    int s = config_server.arg("s").toInt();
    if (s < 0 || s >= NUM_SCREENS) {
        config_server.send(400, "text/plain", "Bad screen index");
        return;
    }
    // Keep WS paused while config page is open — don't resume/re-pause
    // per fragment, that thrashes TCP buffers and wastes iRAM.
    g_config_page_last_seen = millis();
    pause_signalk_ws();           // no-op if already paused
    pause_n2k_updates();          // no-op if already paused

    // NOTE: ui_set_screen() is called AFTER the HTTP response completes
    // (see bottom of this function) to avoid LVGL DMA flushes during TCP sends.

    extern bool test_mode;
    const std::vector<String>& iconFiles = g_iconFiles;
    const std::vector<String>& bgFiles   = g_bgFiles;

    // displayType: use ?type=N override (user changing dropdown) or the stored value
    int displayType = screen_configs[s].display_type;
    if (config_server.hasArg("type")) {
        int t = config_server.arg("type").toInt();
        if (t >= 0 && t < DISPLAY_TYPE_COUNT) displayType = t;
    }

    Serial.printf("[GAUGES] fragment s=%d type=%d iRAM=%u\n", s, displayType,
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    // Build the ENTIRE fragment in the PSRAM-backed String, then send once
    // with Content-Length.  Sending many small chunks via sendContent() queues
    // separate lwIP pbufs (each ~1460 B in iRAM) faster than the browser ACKs
    // them, exhausting iRAM mid-fragment.  One large send lets the TCP stack
    // manage flow control internally within a bounded send window.
    extern String g_http_html_buf;
    extern bool   g_http_html_buf_reserved;
    String& html = g_http_html_buf;
    if (!g_http_html_buf_reserved) {
        html.reserve(8192);  // >4096 → PSRAM via SPIRAM threshold
        g_http_html_buf_reserved = true;
    }
    html.clear();
    // flushHtml is a no-op here — we accumulate everything in PSRAM.
    // The esp_task_wdt_reset() keeps the watchdog happy during long builds.
    auto flushHtml = [&]() { esp_task_wdt_reset(); };
    html += "<h3>Screen " + String(s+1) + "</h3>";

    // Display Type dropdown
    html += "<div style='margin-bottom:16px;'><label>Display Type: <select name='displaytype_" + String(s) + "' id='displaytype_" + String(s) + "' onchange='toggleGaugeConfig(" + String(s) + ")'>";
    for (int i = 0; i < DISPLAY_TYPE_COUNT; ++i) {
        int dt = DISPLAY_TYPE_MENU[i];
        html += "<option value='" + String(dt) + "'";
        if (displayType == dt) html += " selected";
        html += ">" + String(display_type_name(dt)) + "</option>";
    }
    html += "</select></label></div>";

    // Background selection — not applicable for AIS/Attitude/Anchor/Wind/None
    if (displayType < 8 || displayType == DISPLAY_TYPE_HEX || displayType == DISPLAY_TYPE_OCTO) {
    String savedBg = String(screen_configs[s].background_path);
    String savedBgNorm = savedBg; savedBgNorm.toLowerCase();
    savedBgNorm.replace("S://", "S:/");
    while (savedBgNorm.indexOf("//") != -1) savedBgNorm.replace("//", "/");
    html += "<div style='margin-bottom:8px;'><label>Background: <select name='bg_" + String(s) + "' id='bg_image_" + String(s) + "' onchange='toggleBgImageColor(" + String(s) + ")'>";
    html += "<option value=''";
    if (savedBg.length() == 0) html += " selected='selected'";
    html += ">Default</option>";
    for (const auto& b : bgFiles) {
        String iconNorm = b; iconNorm.toLowerCase();
        iconNorm.replace("S://", "S:/");
        while (iconNorm.indexOf("//") != -1) iconNorm.replace("//", "/");
        html += "<option value='" + b + "'";
        if (iconNorm == savedBgNorm && savedBg.length() > 0) html += " selected='selected'";
        html += ">" + b + "</option>";
    }
    html += "<option value='Custom Color'";
    if (savedBg == "Custom Color") html += " selected='selected'";
    if (displayType == DISPLAY_TYPE_GAUGE ||
        displayType == DISPLAY_TYPE_GAUGE_NUMBER) html += " hidden disabled";
    html += ">Custom Color</option>";
    html += "</select></label></div>";
    flushHtml();
    } // end background row

    bool isCustomColor = (String(screen_configs[s].background_path) == "Custom Color");

    // ── Number display config ────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_NUMBER) {
    html += "<h4>Single Value Settings</h4>";
    flushHtml();
    html += "<div style='margin-bottom:8px;'><label>Data Field: ";
    n2k_select(html, "number_path_" + String(s), screen_configs[s].number_path);
    html += "</label></div>";
    html += "<div style='margin-bottom:8px;'><label>Display Label (override): "
            "<input type='text' name='clabel_" + String(s) + "_0' placeholder='e.g. Depth' value='";
    html += label_attr(g_custom_labels[s * LABEL_SLOTS + 0]);
    html += "' style='width:40%;'></label> "
            "<small style='color:#888'>Leave blank to use default field name</small></div>";
    html += "<div style='margin-bottom:8px;'>"; decimals_select(html, s, 0); html += "</div>";
    html += "<div id='number_bg_color_div_" + String(s) + "' style='margin-bottom:8px;display:" + String(isCustomColor ? "block" : "none") + ";'>";
    html += "<label>Background Color: <input name='number_bg_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_bg_color[0] ? screen_configs[s].number_bg_color : "#000000") + "'></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Font Size: <select name='number_font_size_" + String(s) + "'>";
    html += "<option value='2'" + String(screen_configs[s].number_font_size <= 2 ? " selected" : "") + ">Large (96pt)</option>";
    html += "<option value='3'" + String(screen_configs[s].number_font_size == 3 ? " selected" : "") + ">X-Large (120pt)</option>";
    html += "<option value='4'" + String(screen_configs[s].number_font_size == 4 ? " selected" : "") + ">XX-Large (144pt)</option>";
    html += "</select></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Font Color: <input name='number_font_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_font_color[0] ? screen_configs[s].number_font_color : "#FFFFFF") + "'></label></div>";
    // Number alarms
    html += "<div class='icon-section'><h5 style='margin:0 0 8px;'>Alarms</h5>";
    html += "<div style='display:flex;gap:16px;flex-wrap:wrap;'>";
    html += "<div><label>Low Alarm &lt; <input name='num_low_thresh_" + String(s) + "' type='number' step='any' value='" + String(screen_configs[s].min[0][1]) + "' style='width:90px'></label> ";
    html += "<label><input type='checkbox' name='num_low_buz_" + String(s) + "'";
    if (screen_configs[s].buzzer[0][1]) html += " checked";
    html += "> Enable</label></div>";
    html += "<div><label>High Alarm &gt; <input name='num_high_thresh_" + String(s) + "' type='number' step='any' value='" + String(screen_configs[s].max[0][2]) + "' style='width:90px'></label> ";
    html += "<label><input type='checkbox' name='num_high_buz_" + String(s) + "'";
    if (screen_configs[s].buzzer[0][2]) html += " checked";
    html += "> Enable</label></div></div>";
    alarm_note(html, screen_configs[s].number_path);
    html += "</div>";
    } // end displayType == DISPLAY_TYPE_NUMBER
    flushHtml();

    // ── Compass config ───────────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_COMPASS) {
    html += "<h4>Compass Settings</h4>";
    html += "<div style='margin-bottom:8px;'><label>Background Color: <input name='compass_bg_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_bg_color[0] ? screen_configs[s].number_bg_color : "#000000") + "'></label></div>";
    // Heading source (number_path); empty = PGN 127250 heading
    html += "<div style='margin-bottom:8px;'><label>Heading: ";
    n2k_select(html, "compass_hdg_src_" + String(s),
               screen_configs[s].number_path[0] ? String(screen_configs[s].number_path) : String((int)N2K_HEADING));
    html += "</label></div>";
    label_input(html, s, 2, "HDG");
    // Compass extra data fields — use compass_bl_*/compass_br_* names to avoid
    // clashing with the identically-named inputs in the Quad config section.
    html += "<h4>Extra Data Fields</h4><div style='display:flex;gap:16px;flex-wrap:wrap;'>";
    // BL
    html += "<div style='flex:1;min-width:200px;'><h5>Bottom-Left</h5>";
    flushHtml();
    html += "<div style='margin-bottom:4px;'><label>Data Field: ";
    n2k_select(html, "compass_bl_path_" + String(s), screen_configs[s].quad_bl_path);
    html += "</label></div>";
    html += "<div style='margin-bottom:4px;'><label>Font Size: <select name='compass_bl_font_size_" + String(s) + "'>";
    html += "<option value='0'" + String(screen_configs[s].quad_bl_font_size == 0 ? " selected" : "") + ">Small (48pt)</option>";
    html += "<option value='1'" + String(screen_configs[s].quad_bl_font_size == 1 ? " selected" : "") + ">Medium (72pt)</option>";
    html += "<option value='2'" + String(screen_configs[s].quad_bl_font_size == 2 ? " selected" : "") + ">Large (96pt)</option>";
    html += "</select></label></div>";
    html += "<div style='margin-bottom:4px;'><label>Font Color: <input name='compass_bl_font_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].quad_bl_font_color[0] ? screen_configs[s].quad_bl_font_color : "#FFFFFF") + "'></label></div>";
    label_input(html, s, 0, "e.g. SOG");
    html += "<div style='margin-bottom:4px;'>"; decimals_select(html, s, 0); html += "</div></div>";
    // BR
    html += "<div style='flex:1;min-width:200px;'><h5>Bottom-Right</h5>";
    flushHtml();
    html += "<div style='margin-bottom:4px;'><label>Data Field: ";
    n2k_select(html, "compass_br_path_" + String(s), screen_configs[s].quad_br_path);
    html += "</label></div>";
    html += "<div style='margin-bottom:4px;'><label>Font Size: <select name='compass_br_font_size_" + String(s) + "'>";
    html += "<option value='0'" + String(screen_configs[s].quad_br_font_size == 0 ? " selected" : "") + ">Small (48pt)</option>";
    html += "<option value='1'" + String(screen_configs[s].quad_br_font_size == 1 ? " selected" : "") + ">Medium (72pt)</option>";
    html += "<option value='2'" + String(screen_configs[s].quad_br_font_size == 2 ? " selected" : "") + ">Large (96pt)</option>";
    html += "</select></label></div>";
    html += "<div style='margin-bottom:4px;'><label>Font Color: <input name='compass_br_font_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].quad_br_font_color[0] ? screen_configs[s].quad_br_font_color : "#FFFFFF") + "'></label></div>";
    label_input(html, s, 1, "e.g. Depth");
    html += "<div style='margin-bottom:4px;'>"; decimals_select(html, s, 1); html += "</div></div>";
    html += "</div></div>"; // end compass extra fields
    } // end displayType == DISPLAY_TYPE_COMPASS
    flushHtml();

    // ── Wind config ──────────────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_WIND) {
    html += "<h4>Wind Settings</h4>";
    html += "<p style='color:#888;font-size:0.9em;margin:0 0 8px'>Apparent wind from PGN 130306. "
            "True wind, wind direction and drift (PGN 130577) are used when your network sends them, otherwise worked out from boat speed, heading and GPS (shown with a <em>calc</em> tag). "
            "Missing or out-of-date data shows --.</p>";
    html += "<div style='margin-bottom:8px;'><label>Background Color: <input name='wind_bg_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_bg_color[0] ? screen_configs[s].number_bg_color : "#000000") + "'></label></div>";
    sources_section(html, s, DISPLAY_TYPE_WIND);
    html += "<h5 style='margin:8px 0 4px;'>Top Labels</h5>";
    label_input(html, s, 2, "AWS");
    label_input(html, s, 3, "AWA");
    label_input(html, s, 4, "TWA");
    html += "<h4>Bottom Fields</h4><div style='display:flex;gap:16px;flex-wrap:wrap;'>";
    {
        const char* posName[2] = {"bl", "br"};
        const char* title[2]   = {"Bottom-Left (None = TWS)", "Bottom-Right (None = TWD)"};
        const char* paths[2]   = {screen_configs[s].quad_bl_path, screen_configs[s].quad_br_path};
        const char* cols[2]    = {screen_configs[s].quad_bl_font_color, screen_configs[s].quad_br_font_color};
        for (int f = 0; f < 2; f++) {
            String pre = "wind_" + String(posName[f]) + "_";
            html += "<div style='flex:1;min-width:200px;'><h5>" + String(title[f]) + "</h5>";
            flushHtml();
            html += "<div style='margin-bottom:4px;'><label>Data Field: ";
            n2k_select(html, pre + "path_" + String(s), paths[f]);
            html += "</label></div>";
            html += "<div style='margin-bottom:4px;'><label>Font Color: <input name='" + pre + "font_color_" + String(s) + "' type='color' value='" + String(cols[f][0] ? cols[f] : "#FFFFFF") + "'></label></div>";
            label_input(html, s, f, f == 0 ? "e.g. TWS" : "e.g. TWD");
            html += "<div style='margin-bottom:4px;'>"; decimals_select(html, s, f); html += "</div></div>";
        }
    }
    html += "</div>";
    } // end displayType == DISPLAY_TYPE_WIND
    flushHtml();

    // ── Dual display config ──────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_DUAL) {
    html += "<h4>Dual Value Settings</h4>";
    html += "<div id='dual_bg_color_div_" + String(s) + "' style='margin-bottom:8px;display:" + String(isCustomColor ? "block" : "none") + ";'>";
    html += "<label>Background Color: <input name='dual_bg_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_bg_color[0] ? screen_configs[s].number_bg_color : "#000000") + "'></label></div>";
    // Top
    html += "<h5>Top Display</h5>";
    flushHtml();
    html += "<div style='margin-bottom:8px;'><label>Data Field: ";
    n2k_select(html, "dual_top_path_" + String(s), screen_configs[s].dual_top_path);
    html += "</label></div>";
    html += "<div style='margin-bottom:8px;'><label>Display Label (override): "
            "<input type='text' name='clabel_" + String(s) + "_0' placeholder='e.g. Speed' value='";
    html += label_attr(g_custom_labels[s * LABEL_SLOTS + 0]);
    html += "' style='width:40%;'></label></div>";
    html += "<div style='margin-bottom:8px;'>"; decimals_select(html, s, 0); html += "</div>";
    html += "<div style='margin-bottom:8px;'><label>Font Size: <select name='dual_top_font_size_" + String(s) + "'>";
    for (int fs = 0; fs < 5; fs++) {
        const char* fsNames[] = {"Small (48pt)","Medium (72pt)","Large (96pt)","X-Large (120pt)","XX-Large (144pt)"};
        html += "<option value='" + String(fs) + "'";
        if (screen_configs[s].dual_top_font_size == fs) html += " selected";
        html += ">" + String(fsNames[fs]) + "</option>";
    }
    html += "</select></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Font Color: <input name='dual_top_font_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].dual_top_font_color[0] ? screen_configs[s].dual_top_font_color : "#FFFFFF") + "'></label></div>";
    // Top alarms
    html += "<div class='icon-section'><h5 style='margin:0 0 6px;'>Alarms</h5><div style='display:flex;gap:16px;flex-wrap:wrap;'>";
    html += "<label>Low &lt; <input name='dual_top_low_thresh_" + String(s) + "' type='number' step='any' value='" + String(screen_configs[s].min[0][1]) + "' style='width:90px'></label> ";
    html += "<label><input type='checkbox' name='dual_top_low_buz_" + String(s) + "'";
    if (screen_configs[s].buzzer[0][1]) html += " checked";
    html += "> Enable</label> ";
    html += "<label>High &gt; <input name='dual_top_high_thresh_" + String(s) + "' type='number' step='any' value='" + String(screen_configs[s].max[0][2]) + "' style='width:90px'></label> ";
    html += "<label><input type='checkbox' name='dual_top_high_buz_" + String(s) + "'";
    if (screen_configs[s].buzzer[0][2]) html += " checked";
    html += "> Enable</label></div>";
    alarm_note(html, screen_configs[s].dual_top_path);
    html += "</div>";
    flushHtml();
    // Bottom
    html += "<h5>Bottom Display</h5>";
    flushHtml();
    html += "<div style='margin-bottom:8px;'><label>Data Field: ";
    n2k_select(html, "dual_bottom_path_" + String(s), screen_configs[s].dual_bottom_path);
    html += "</label></div>";
    html += "<div style='margin-bottom:8px;'><label>Display Label (override): "
            "<input type='text' name='clabel_" + String(s) + "_1' placeholder='e.g. Depth' value='";
    html += label_attr(g_custom_labels[s * LABEL_SLOTS + 1]);
    html += "' style='width:40%;'></label></div>";
    html += "<div style='margin-bottom:8px;'>"; decimals_select(html, s, 1); html += "</div>";
    html += "<div style='margin-bottom:8px;'><label>Font Size: <select name='dual_bottom_font_size_" + String(s) + "'>";
    for (int fs = 0; fs < 5; fs++) {
        const char* fsNames[] = {"Small (48pt)","Medium (72pt)","Large (96pt)","X-Large (120pt)","XX-Large (144pt)"};
        html += "<option value='" + String(fs) + "'";
        if (screen_configs[s].dual_bottom_font_size == fs) html += " selected";
        html += ">" + String(fsNames[fs]) + "</option>";
    }
    html += "</select></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Font Color: <input name='dual_bottom_font_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].dual_bottom_font_color[0] ? screen_configs[s].dual_bottom_font_color : "#FFFFFF") + "'></label></div>";
    // Bottom alarms
    html += "<div class='icon-section'><h5 style='margin:0 0 6px;'>Alarms</h5><div style='display:flex;gap:16px;flex-wrap:wrap;'>";
    html += "<label>Low &lt; <input name='dual_bot_low_thresh_" + String(s) + "' type='number' step='any' value='" + String(screen_configs[s].min[1][1]) + "' style='width:90px'></label> ";
    html += "<label><input type='checkbox' name='dual_bot_low_buz_" + String(s) + "'";
    if (screen_configs[s].buzzer[1][1]) html += " checked";
    html += "> Enable</label> ";
    html += "<label>High &gt; <input name='dual_bot_high_thresh_" + String(s) + "' type='number' step='any' value='" + String(screen_configs[s].max[1][2]) + "' style='width:90px'></label> ";
    html += "<label><input type='checkbox' name='dual_bot_high_buz_" + String(s) + "'";
    if (screen_configs[s].buzzer[1][2]) html += " checked";
    html += "> Enable</label></div>";
    alarm_note(html, screen_configs[s].dual_bottom_path);
    html += "</div>";
    } // end displayType == DISPLAY_TYPE_DUAL
    flushHtml();

    // ── Quad / Hex / Octo value config ───────────────────────────────
    if (multi_value_count(displayType) > 0) {
    const int mvCount = multi_value_count(displayType);
    ScreenConfig* mc = &screen_configs[s];
    html += "<h4>" + String(display_type_name(displayType)) + " Settings</h4>";
    html += "<p style='color:#888;margin:0 0 8px;'>" + String(mvCount) +
            " values in two rows across the full width of the screen.</p>";
    html += "<div style='margin-bottom:8px;'><label>Background Color: <input name='mv_bg_color_" + String(s) + "' type='color' value='" + String(mc->number_bg_color[0] ? mc->number_bg_color : "#000000") + "'></label></div>";
    // Biggest font that suits the cell width (narrower cells on Hex / Octo)
    static const char* const fsNames[] = {"Small (48pt)","Medium (72pt)","Large (96pt)","X-Large (120pt)","XX-Large (144pt)"};
    const int fsMax = mvCount == 4 ? 4 : mvCount == 6 ? 3 : 2;
    for (int k = 0; k < mvCount; ++k) {
        String id = String(k) + "_" + String(s);
        html += "<h5>Value " + String(k + 1) + " (" + String(multi_slot_place(mvCount, k)) + ")</h5>";
        flushHtml();
        html += "<div style='margin-bottom:4px;'><label>Data Field: ";
        n2k_select(html, "mv_path_" + id, multi_slot_path(mc, k));
        html += "</label></div>";
        html += "<div style='margin-bottom:4px;'><label>Display Label (override): "
                "<input type='text' name='clabel_" + String(s) + "_" + String(k) + "' placeholder='e.g. Speed' value='";
        html += label_attr(g_custom_labels[s * LABEL_SLOTS + k]);
        html += "' style='width:35%;'></label></div>";
        html += "<div style='margin-bottom:4px;'>"; decimals_select(html, s, k); html += "</div>";
        uint8_t size = *multi_slot_font_size(mc, k);
        if (size > fsMax) size = fsMax;
        html += "<div style='margin-bottom:4px;'><label>Font Size: <select name='mv_font_size_" + id + "'>";
        for (int fs = 0; fs <= fsMax; fs++) {
            html += "<option value='" + String(fs) + "'";
            if (size == fs) html += " selected";
            html += ">" + String(fsNames[fs]) + "</option>";
        }
        html += "</select></label></div>";
        const char* color = multi_slot_font_color(mc, k);
        html += "<div style='margin-bottom:4px;'><label>Font Color: <input name='mv_font_color_" + id + "' type='color' value='" + String(color[0] ? color : "#FFFFFF") + "'></label></div>";
        html += "<div class='icon-section'><h5 style='margin:0 0 6px;'>Alarms</h5><div style='display:flex;gap:8px;flex-wrap:wrap;'>";
        html += "<label>Low &lt; <input name='mv_low_thresh_" + id + "' type='number' step='any' value='" + String(multi_slot_low(mc, k)) + "' style='width:80px'></label> ";
        html += "<label><input type='checkbox' name='mv_low_buz_" + id + "'";
        if (multi_slot_low_buz(mc, k)) html += " checked";
        html += "> Enable</label> ";
        html += "<label>High &gt; <input name='mv_high_thresh_" + id + "' type='number' step='any' value='" + String(multi_slot_high(mc, k)) + "' style='width:80px'></label> ";
        html += "<label><input type='checkbox' name='mv_high_buz_" + id + "'";
        if (multi_slot_high_buz(mc, k)) html += " checked";
        html += "> Enable</label></div>";
        alarm_note(html, multi_slot_path(mc, k));
        html += "</div>";
    }
    flushHtml();
    } // end Quad / Hex / Octo

    // ── None ─────────────────────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_NONE) {
    html += "<p style='background:#fff3e0;color:#333;border:1px solid #ffcc80;border-radius:6px;padding:8px 10px;'>"
            "This screen is switched off: the display skips it when swiping and auto-scrolling. "
            "Its other settings are kept for when you choose a display type again.</p>";
    }
    flushHtml();

    // ── Gauge config ─────────────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_GAUGE || displayType == DISPLAY_TYPE_GAUGE_NUMBER) {
    for (int g = 0; g < 2; ++g) {
        if (g == 0) {
            html += "<div style='margin-bottom:8px;'><label>Show Bottom Gauge: <input type='checkbox' name='showbottom_" + String(s) + "'";
            if (screen_configs[s].show_bottom) html += " checked";
            html += "></label></div>";
        }
        int idx = s * 2 + g;
        if (g == 1 && !screen_configs[s].show_bottom) {
            html += "<div style='margin-bottom:8px;'><em>Bottom gauge disabled for this screen.</em></div>";
            continue;
        }
        html += "<b>" + String(g == 0 ? "Top Gauge" : "Bottom Gauge") + "</b>";
        flushHtml();
        html += "<div style='margin-bottom:8px;'><label>Data Field: ";
        n2k_select(html, "skpath_" + String(s) + "_" + String(g), signalk_paths[idx]);
        html += "</label></div>";
        // Calibration points
        html += "<table class='table'><tr><th>Point</th><th>Angle</th><th>Value</th><th>Test</th></tr>";
        for (int p = 0; p < 5; ++p) {
            html += "<tr><td>" + String(p+1) + "</td>";
            html += "<td><input name='angle_" + String(s) + "_" + String(g) + "_" + String(p) + "' type='number' value='" + String(gauge_cal[s][g][p].angle) + "'></td>";
            html += "<td><input name='value_" + String(s) + "_" + String(g) + "_" + String(p) + "' type='number' step='any' value='" + String(gauge_cal[s][g][p].value) + "'></td>";
            html += "<td><button type='button' onclick='testGaugePoint(" + String(s) + "," + String(g) + "," + String(p) + ")' ";
            html += (test_mode ? "" : "disabled ");
            html += "style='padding:4px 8px;font-size:0.9em;background-color:";
            html += (test_mode ? "#4a90e2" : "#cccccc");
            html += ";color:#fff;border:1px solid #2d5a8f;border-radius:4px;cursor:";
            html += (test_mode ? "pointer" : "not-allowed");
            html += ";'>Test</button></td></tr>";
        }
        html += "</table>";
        // Icon controls
        String savedIcon = String(screen_configs[s].icon_paths[g]);
        String savedIconNorm = savedIcon; savedIconNorm.toLowerCase();
        savedIconNorm.replace("S://", "S:/");
        while (savedIconNorm.indexOf("//") != -1) savedIconNorm.replace("//", "/");
        html += "<div class='icon-section'><div class='icon-row'>";
        html += "<div style='margin-bottom:8px;'><label>Icon: <select name='icon_" + String(s) + "_" + String(g) + "'>";
        html += "<option value=''";
        if (savedIcon.length() == 0) html += " selected='selected'";
        html += ">None</option>";
        for (const auto& icon : iconFiles) {
            String iconNorm = icon; iconNorm.toLowerCase();
            iconNorm.replace("S://", "S:/");
            while (iconNorm.indexOf("//") != -1) iconNorm.replace("//", "/");
            html += "<option value='" + icon + "'";
            if (iconNorm == savedIconNorm && savedIcon.length() > 0) html += " selected='selected'";
            html += ">" + icon + "</option>";
        }
        html += "</select></label></div>";
        // Icon position
        int curPos = screen_configs[s].icon_pos[g];
        html += "<div style='margin-bottom:8px;'><label>Icon Position: <select name='iconpos_" + String(s) + "_" + String(g) + "'>";
        struct { int v; const char *n; } posopts[] = { {0,"Top"}, {1,"Right"}, {2,"Bottom"}, {3,"Left"} };
        for (int _po = 0; _po < 4; ++_po) {
            html += "<option value='" + String(posopts[_po].v) + "'";
            if (curPos == posopts[_po].v) html += " selected='selected'";
            html += ">" + String(posopts[_po].n) + "</option>";
        }
        html += "</select></label></div></div>"; // close icon-row
        // Zone controls. Gauge + Value has no bottom gauge, and keeps its
        // centre value's alarm limits in that one's zones.
        if (g == 1 && displayType == DISPLAY_TYPE_GAUGE_NUMBER) { html += "</div>"; continue; }
        html += "<div class='zone-row'>";
        for (int i = 1; i <= 4; ++i) {
            float minVal = screen_configs[s].min[g][i];
            float maxVal = screen_configs[s].max[g][i];
            String colorVal = safeColor(screen_configs[s].color[g][i], "#000000");
            bool transVal = screen_configs[s].transparent[g][i] != 0;
            bool bzrVal = screen_configs[s].buzzer[g][i] != 0;
            html += "<div class='zone-item'><label>Min " + String(i) + ": <input name='mnv" + String(s) + String(g) + String(i) + "' type='number' step='any' value='" + String(minVal) + "' style='width:100px'></label></div>";
            html += "<div class='zone-item'><label>Max " + String(i) + ": <input name='mxv" + String(s) + String(g) + String(i) + "' type='number' step='any' value='" + String(maxVal) + "' style='width:100px'></label></div>";
            html += "<div class='zone-item'><label>Color: <input class='color-input' name='clr" + String(s) + String(g) + String(i) + "' type='color' value='" + colorVal + "'></label></div>";
            html += "<div class='zone-item small'><label>Transparent <input name='trn" + String(s) + String(g) + String(i) + "' type='checkbox'";
            if (transVal) html += " checked";
            html += "></label></div>";
            html += "<div class='zone-item small'><label>Alarm <input name='bzr" + String(s) + String(g) + String(i) + "' type='checkbox'";
            if (bzrVal) html += " checked";
            html += "></label></div>";
        }
        html += "</div>"; // close zone-row
        {
            const String raw = data_field_unit(data_field_id_from_stored(signalk_paths[idx]));
            static const char* const NAMES[][2] = {{"K", "kelvin (&deg;C + 273.15)"}, {"Pa", "pascals (bar &times; 100000)"},
                {"Hz", "turns per second (RPM &divide; 60)"}, {"ratio", "0 to 1 (1 = 100%)"}, {"m3", "cubic metres (litres &divide; 1000)"},
                {"rad", "radians"}, {"s", "seconds"}, {"m/s", "metres per second (knots &times; 0.514)"}, {"m_depth", "metres"}};
            const char* name = raw.c_str();
            for (const auto& n : NAMES) if (raw == n[0]) name = n[1];
            html += "<small style='color:#888'>Alarm: " + String(ALARM_HELP) + " while the value is between that Min and Max.";
            if (name[0]) html += " Min and Max are like the calibration values above: this field's are in " + String(name) + ".";
            html += "</small>";
        }
        html += "</div>"; // close icon-section
        flushHtml();
    }
    } // end displayType == GAUGE or GAUGE_NUMBER
    flushHtml();

    // ── Gauge + Number config ────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_GAUGE_NUMBER) {
    html += "<h4>Centre Value</h4>";
    flushHtml();
    html += "<div style='margin-bottom:8px;'><label>Data Field: ";
    n2k_select(html, "gauge_num_center_path_" + String(s), screen_configs[s].gauge_num_center_path);
    html += "</label></div>";
    html += "<div style='margin-bottom:8px;'><label>Display Label (override): "
            "<input type='text' name='clabel_" + String(s) + "_0' placeholder='e.g. RPM' value='";
    html += label_attr(g_custom_labels[s * LABEL_SLOTS + 0]);
    html += "' style='width:40%;'></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Font Size: <select name='gauge_num_center_font_size_" + String(s) + "'>";
    for (int fs = 0; fs < 5; fs++) {
        const char* fsNames[] = {"Small (48pt)","Medium (72pt)","Large (96pt)","X-Large (120pt)","XX-Large (144pt)"};
        html += "<option value='" + String(fs) + "'";
        if (screen_configs[s].gauge_num_center_font_size == fs) html += " selected";
        html += ">" + String(fsNames[fs]) + "</option>";
    }
    html += "</select></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Font Color: <input name='gauge_num_center_font_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].gauge_num_center_font_color[0] ? screen_configs[s].gauge_num_center_font_color : "#FFFFFF") + "'></label></div>";
    // Center number alarms
    html += "<div class='icon-section'><h5 style='margin:0 0 8px;'>Alarms</h5><div style='display:flex;gap:16px;flex-wrap:wrap;'>";
    html += "<div><label>Low Alarm &lt; <input name='gnum_low_thresh_" + String(s) + "' type='number' step='any' value='" + String(screen_configs[s].min[1][1]) + "' style='width:90px'></label> ";
    html += "<label><input type='checkbox' name='gnum_low_buz_" + String(s) + "'";
    if (screen_configs[s].buzzer[1][1]) html += " checked";
    html += "> Enable</label></div>";
    html += "<div><label>High Alarm &gt; <input name='gnum_high_thresh_" + String(s) + "' type='number' step='any' value='" + String(screen_configs[s].max[1][2]) + "' style='width:90px'></label> ";
    html += "<label><input type='checkbox' name='gnum_high_buz_" + String(s) + "'";
    if (screen_configs[s].buzzer[1][2]) html += " checked";
    html += "> Enable</label></div></div>";
    alarm_note(html, screen_configs[s].gauge_num_center_path);
    html += "</div>";
    } // end displayType == DISPLAY_TYPE_GAUGE_NUMBER
    flushHtml();

    // ── Graph config ─────────────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_GRAPH) {
    html += "<h4>Graph Display Settings</h4>";
    flushHtml();
    html += "<div style='margin-bottom:8px;'><label>Chart Type: <select name='graph_chart_type_" + String(s) + "'>";
    const char* ctNames[] = {"Line Chart","Bar Chart","Scatter Plot"};
    for (int ct = 0; ct < 3; ct++) {
        html += "<option value='" + String(ct) + "'";
        if (screen_configs[s].graph_chart_type == ct) html += " selected";
        html += ">" + String(ctNames[ct]) + "</option>";
    }
    html += "</select></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Time Range: <select name='graph_time_range_" + String(s) + "'>";
    const char* trNames[] = {"10 seconds","30 seconds","1 minute","5 minutes","10 minutes","30 minutes"};
    for (int tr = 0; tr < 6; tr++) {
        html += "<option value='" + String(tr) + "'";
        if (screen_configs[s].graph_time_range == tr) html += " selected";
        html += ">" + String(trNames[tr]) + "</option>";
    }
    html += "</select></label></div>";
    html += "<h5 style='margin-top:16px;'>Series 1 (top)</h5>";
    flushHtml();
    html += "<div style='margin-bottom:8px;'><label>Data Field: ";
    n2k_select(html, "graph_path_1_" + String(s), screen_configs[s].number_path);
    html += "</label> <small style='color:#888'>None: no line or label row; the graph uses the space</small></div>";
    label_input(html, s, 0, "e.g. Boat Speed");
    html += "<div style='margin-bottom:8px;'><label>Color: <input name='graph_color_1_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_font_color[0] ? screen_configs[s].number_font_color : "#00FF00") + "'></label> ";
    decimals_select(html, s, 0);
    html += " <small style='color:#888'>for the value and its axis (left)</small></div>";
    html += "<h5 style='margin-top:16px;'>Series 2 (bottom, optional)</h5>";
    flushHtml();
    html += "<div style='margin-bottom:8px;'><label>Data Field: ";
    n2k_select(html, "graph_path_2_" + String(s), screen_configs[s].graph_path_2);
    html += "</label></div>";
    label_input(html, s, 1, "e.g. Wind Speed");
    html += "<div style='margin-bottom:8px;'><label>Color: <input name='graph_color_2_" + String(s) + "' type='color' value='" + String(screen_configs[s].graph_color_2[0] ? screen_configs[s].graph_color_2 : "#FF0000") + "'></label> ";
    decimals_select(html, s, 1);
    html += " <small style='color:#888'>for the value and its axis (right)</small></div>";
    bool isCustomColorGraph = (String(screen_configs[s].background_path) == "Custom Color");
    html += "<div id='graph_bg_color_div_" + String(s) + "' style='margin-bottom:8px;display:" + String(isCustomColorGraph ? "block" : "none") + ";'>";
    html += "<label>Background Color: <input name='graph_bg_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_bg_color[0] ? screen_configs[s].number_bg_color : "#000000") + "'></label></div>";
    } // end displayType == DISPLAY_TYPE_GRAPH
    flushHtml();

    // ── Position Display config ──────────────────────────────────────
    if (displayType == DISPLAY_TYPE_POSITION) {
    html += "<h4>Position Display Settings</h4>";
    html += "<div style='margin-bottom:8px;'><label>Coordinate Format: <select name='pos_coord_format_" + String(s) + "'>";
    const char* cfNames[] = {"Decimal Degrees (DD)","Degrees Minutes Seconds (DMS)","Degrees Decimal Minutes (DDM)"};
    for (int cf = 0; cf < 3; cf++) {
        html += "<option value='" + String(cf) + "'";
        if (screen_configs[s].number_font_size == cf) html += " selected";
        html += ">" + String(cfNames[cf]) + "</option>";
    }
    html += "</select></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Lat/Lon Colour: <input name='pos_latlon_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].pos_latlon_color[0] ? screen_configs[s].pos_latlon_color : "#ffffff") + "'></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Time Colour: <input name='pos_time_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].pos_time_color[0] ? screen_configs[s].pos_time_color : "#64dcb4") + "'></label></div>";
    html += "<div style='margin-bottom:8px;'><label>Divider / Title Colour: <input name='pos_divider_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].pos_divider_color[0] ? screen_configs[s].pos_divider_color : "#324678") + "'></label></div>";
    bool isCustomColorPos = (String(screen_configs[s].background_path) == "Custom Color");
    html += "<div id='pos_bg_color_div_" + String(s) + "' style='margin-bottom:8px;display:" + String(isCustomColorPos ? "block" : "none") + ";'>";
    html += "<label>Background Colour: <input name='pos_bg_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_bg_color[0] ? screen_configs[s].number_bg_color : "#000000") + "'></label></div>";
    html += "<h5 style='margin:8px 0 4px;'>Labels</h5>";
    label_input(html, s, 2, "POSITION & TIME");
    label_input(html, s, 0, "LAT");
    label_input(html, s, 1, "LON");
    sources_section(html, s, DISPLAY_TYPE_POSITION);
    } // end displayType == DISPLAY_TYPE_POSITION
    flushHtml();

    // ── AIS Display config ───────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_AIS) {
    html += "<h4>AIS Radar Settings</h4>";
    html += "<p style='color:#aaa;'>The + and &minus; buttons on the display change the range too.</p>";
    html += "<div style='margin-bottom:8px;'><label>Range: <select name='ais_range_" + String(s) + "'>";
    const char* aisRangeNames[] = {"0.1 NM","0.5 NM","1 NM","2 NM","5 NM","10 NM","20 NM"};
    for (int ar = 0; ar < 7; ar++) {
        html += "<option value='" + String(ar) + "'";
        if (screen_configs[s].graph_time_range == ar) html += " selected";
        html += ">" + String(aisRangeNames[ar]) + "</option>";
    }
    html += "</select></label></div>";
    html += "<div style='margin-bottom:8px;'>";
    html += "<label>Background Colour: <input name='ais_bg_color_" + String(s) + "' type='color' value='" + String(screen_configs[s].number_bg_color[0] ? screen_configs[s].number_bg_color : "#001020") + "'></label></div>";
    html += "<h5 style='margin:8px 0 4px;'>Labels</h5>";
    label_input(html, s, 0, "COG");
    label_input(html, s, 1, "SOG");
    sources_section(html, s, DISPLAY_TYPE_AIS);
    } // end displayType == DISPLAY_TYPE_AIS
    flushHtml();

    // ── Attitude Display config ───────────────────────────────────────
    if (displayType == DISPLAY_TYPE_ATTITUDE) {
    html += "<h4>Attitude Indicator Settings</h4>";
    html += "<p style='color:#aaa;'>Pitch and roll from a heel/pitch sensor, autopilot or MFD (NMEA 2000 PGN 127257 unless chosen below).</p>";
    html += "<p style='color:#aaa;'><b>Set Level</b> &mdash; snaps the current reading (from the saved sources) as the zero reference. <b>Clear Level</b> &mdash; removes the offset. The level is shared with the Navigation screen.</p>";
    sources_section(html, s, DISPLAY_TYPE_ATTITUDE);
    html += "<h5 style='margin:8px 0 4px;'>Labels</h5>";
    label_input(html, s, 0, "Trim");
    label_input(html, s, 1, "Heel");
    label_input(html, s, 2, "ROT");
    html += "<div style='display:flex;gap:12px;margin-bottom:8px;'>";
    html += "<button type='button' style='padding:8px 20px;font-size:16px;' onclick=\"fetch('/api/imu_calibrate?s=" + String(s) + "',{method:'POST'}).then(r=>r.text()).then(t=>alert(t))\">Set Level</button>";
    html += "<button type='button' style='padding:8px 20px;font-size:16px;' onclick=\"fetch('/api/imu_clear',{method:'POST'}).then(r=>r.text()).then(t=>alert(t))\">Clear Level</button>";
    html += "</div>";
    } // end displayType == DISPLAY_TYPE_ATTITUDE

    // ── Navigation config ─────────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_NAV) {
    ScreenConfig* nc = &screen_configs[s];
    html += "<h4>Navigation Settings</h4>";
    html += "<p style='color:#888;font-size:0.9em;margin:0 0 8px'>An attitude indicator in the middle, "
            "a moving tape down each side with a small readout above and below it, and a heading tape across the bottom. "
            "Choose None for a part you don't want filled. Data more than 5 seconds old shows --.</p>";
    html += "<div class='icon-section' style='margin-bottom:12px;'><h5 style='margin:0 0 6px;'>Attitude Indicator</h5>";
    {
        static const char* const attName[2] = {"Pitch", "Roll"};
        for (int k = 0; k < 2; k++) {
            flushHtml();
            html += "<div style='margin-bottom:4px;'><label>" + String(attName[k]) + ": ";
            n2k_select(html, "nav_att_path_" + String(k) + "_" + String(s), nc->nav_att_path[k]);
            html += "</label></div>";
        }
    }
    {
        // Perspective grid on the ground
        static const struct { uint8_t v; const char* name; } gridOpts[3] = {
            {0, "Off"}, {NAV_GRID_ON, "Fixed"}, {NAV_GRID_ON | NAV_GRID_MOVE, "Moves with speed and heading"}};
        const uint8_t g = (nc->nav_grid & NAV_GRID_ON) ? (nc->nav_grid & (NAV_GRID_ON | NAV_GRID_MOVE)) : 0;
        html += "<div style='margin-bottom:4px;'><label>Ground Grid: <select name='nav_grid_" + String(s) + "'>";
        for (const auto& o : gridOpts) {
            html += "<option value='" + String(o.v) + "'";
            if (g == o.v) html += " selected";
            html += ">" + String(o.name) + "</option>";
        }
        html += "</select></label> <small style='color:#888'>faint perspective lines on the brown ground; "
                "moving, they slide with the speed (over ground, else through the water) and turn with the heading</small></div>";
        html += "<div style='margin-bottom:4px;display:flex;gap:4px 14px;flex-wrap:wrap;align-items:center;'>"
                "<label title='0 = the lines meet at one point on the horizon; higher = they meet above it, so they reach the horizon spread out'>"
                "Perspective Spread: <input name='nav_gspread_" + String(s) + "' type='number' min='0' max='100' step='1' value='" +
                String(nav_grid_spread_pct(nc)) + "' style='width:60px'> %</label>"
                "<label title='100 = standard; smaller = more, closer lines'>Tile Size: <input name='nav_gtile_" + String(s) +
                "' type='number' min='25' max='250' step='5' value='" + String(nav_grid_tile_pct(nc)) + "' style='width:60px'> %</label>"
                "<small style='color:#888'>spread 0 = lines meet at one point on the horizon; higher = they reach the horizon spread out</small></div>";
    }
    html += "<div style='display:flex;gap:12px;flex-wrap:wrap;margin-top:6px;'>";
    html += "<button type='button' style='padding:6px 16px;' onclick=\"fetch('/api/imu_calibrate?s=" + String(s) + "',{method:'POST'}).then(r=>r.text()).then(t=>alert(t))\">Set Level</button>";
    html += "<button type='button' style='padding:6px 16px;' onclick=\"fetch('/api/imu_clear',{method:'POST'}).then(r=>r.text()).then(t=>alert(t))\">Clear Level</button>";
    html += "<small style='color:#888;align-self:center;'>Set Level takes the current pitch and roll as level, from the saved sources; "
            "so does the round button at the bottom right of the display. The level is shared with the Attitude screen.</small></div></div>";
    // Laid out as on the screen: left and right columns, heading last
    static const int navOrder[NAV_FIELD_COUNT] = {
        NAV_LEFT_TOP, NAV_RIGHT_TOP, NAV_LEFT_TAPE, NAV_RIGHT_TAPE,
        NAV_LEFT_BOTTOM, NAV_RIGHT_BOTTOM,
        NAV_ADI_TL, NAV_ADI_TR, NAV_ADI_BL, NAV_ADI_BR, NAV_HEADING};
    static const char* const navNames[NAV_FIELD_COUNT] = {
        "Left Tape", "Right Tape", "Heading Tape (bottom)",
        "Left, Above Tape", "Left, Below Tape", "Right, Above Tape", "Right, Below Tape",
        "Attitude, Top Left (sky)", "Attitude, Top Right (sky)",
        "Attitude, Bottom Left (ground)", "Attitude, Bottom Right (ground)"};
    html += "<div style='display:flex;gap:12px;flex-wrap:wrap;'>";
    for (int i = 0; i < NAV_FIELD_COUNT; i++) {
        const int k = navOrder[i];
        String id = String(k) + "_" + String(s);
        html += "<div class='icon-section' style='flex:1 1 45%;min-width:260px;box-sizing:border-box;'><h5 style='margin:0 0 6px;'>" + String(navNames[k]) + "</h5>";
        flushHtml();
        html += "<div style='margin-bottom:4px;'><label>Data Field: ";
        n2k_select(html, "nav_path_" + id, nav_field_path(nc, k));
        html += "</label></div>";
        if (k == NAV_HEADING)
            html += "<div style='margin-bottom:4px;'><small style='color:#888'>An angle in degrees: heading, COG, bearing to waypoint&hellip;</small></div>";
        html += "<div style='margin-bottom:4px;'><label>Display Label (override): "
                "<input type='text' name='clabel_" + String(s) + "_" + String(k) + "' placeholder='e.g. SOG' value='";
        html += label_attr(g_custom_labels[s * LABEL_SLOTS + k]);
        html += "' style='width:35%;'></label></div>";
        const char* ncol = nav_field_color(nc, k);
        html += "<div style='margin-bottom:4px;'><label>Value Color: <input name='nav_color_" + id + "' type='color' value='" + String(ncol[0] ? ncol : "#FFFFFF") + "'></label></div>";
        html += "<div style='margin-bottom:4px;'>"; decimals_select(html, s, k); html += "</div>";
        if (k != NAV_HEADING) {   // a heading is 0-360: always positive
            html += "<div style='margin-bottom:4px;'><label><input type='checkbox' name='nav_sign_" + id + "' value='1'";
            if (nav_field_plus_sign(nc, k)) html += " checked";
            html += "> Show +/- prefix</label> <small style='color:#888'>e.g. pitch +20.0, not 20.0</small></div>";
        }
        if (k >= NAV_ADI_TL && k <= NAV_ADI_BR) {
            uint8_t cs = nc->nav_corner_size[k - NAV_ADI_TL];
            html += "<div style='margin-bottom:4px;'><label>Size: <select name='nav_csize_" + id + "'>";
            static const char* const csNames[3] = {"Large", "Medium", "Small"};
            for (int c = 0; c < 3; c++) {
                html += "<option value='" + String(c) + "'";
                if (cs == c) html += " selected";
                html += ">" + String(csNames[c]) + "</option>";
            }
            html += "</select></label></div>";
        }
        if (k == NAV_LEFT_TAPE || k == NAV_RIGHT_TAPE) {
            html += "<div style='margin-bottom:4px;'><label>Tape Range: <input name='nav_range_" + id + "' type='number' step='any' min='0' value='" + String(nc->nav_range[k]) + "' style='width:80px'></label> "
                    "<small style='color:#888'>span of values shown down the tape; 0 = automatic</small></div>";
            // Waterfall graph behind the tape
            html += "<div style='margin-bottom:4px;'><label><input type='checkbox' name='nav_gon_" + id + "' value='1'";
            if (nc->nav_graph_on[k]) html += " checked";
            html += "> Show graph</label> <small style='color:#888'>the value over time, newest at the top</small></div>";
            {
                static const struct { uint8_t bit; const char* name; const char* tip; } gopts[2] = {
                    {NAV_GRAPH_CENTRE_LINE,  "Show centre line",  "grey line midway across the graph"},
                    {NAV_GRAPH_CURRENT_LINE, "Show current line", "grey line at the latest reading"}};
                html += "<div style='margin-bottom:4px;display:flex;gap:4px 14px;flex-wrap:wrap;align-items:center;'>";
                for (const auto& o : gopts) {
                    html += "<label title='" + String(o.tip) + "'><input type='checkbox' name='nav_gopt_" + String(o.bit) + "_" + id + "' value='1'";
                    if (nc->nav_graph_opts[k] & o.bit) html += " checked";
                    html += "> " + String(o.name) + "</label>";
                }
                // The stat at the bottom of the tape (in place of the graph's
                // bottom axis when the graph is on); shown with or without the graph
                static const char* const statNames[NAV_STAT_COUNT] = {
                    "None", "Average", "Median", "Minimum", "Maximum", "Range (max - min)", "Standard deviation"};
                const int st = nav_graph_stat(nc->nav_graph_opts[k]);
                html += "<label title='over the time range, at the bottom of the tape (in place of the graph&#39;s bottom axis); shown with or without the graph'>Stat: <select name='nav_gstat_" + id + "'>";
                for (int i = 0; i < NAV_STAT_COUNT; i++) {
                    html += "<option value='" + String(i) + "'";
                    if (st == i) html += " selected";
                    html += ">" + String(statNames[i]) + "</option>";
                }
                html += "</select></label></div>";
            }
            html += "<div style='margin-bottom:4px;'><label title='for the graph and the stat'>Time Range: <select name='nav_grange_" + id + "'>";
            {
                static const char* const trNames[] = {"10 seconds","30 seconds","1 minute","5 minutes","10 minutes","30 minutes"};
                uint8_t gr = nc->nav_graph_range[k] <= 5 ? nc->nav_graph_range[k] : GRAPH_TIME_1M;
                for (int tr = 0; tr < 6; tr++) {
                    html += "<option value='" + String(tr) + "'";
                    if (gr == tr) html += " selected";
                    html += ">" + String(trNames[tr]) + "</option>";
                }
            }
            html += "</select></label> ";
            html += "<label>Graph Color: <input name='nav_gcol_" + id + "' type='color' value='" +
                    String(nc->nav_graph_color[k][0] ? nc->nav_graph_color[k] : "#00E040") + "'></label></div>";
        }
        html += "</div>";
    }
    html += "</div>";
    flushHtml();
    } // end displayType == DISPLAY_TYPE_NAV

    // ── Dial gauge config ─────────────────────────────────────────────────
    // One dial, or two side by side (Dual Dial): the second's fields end "_1"
    if (dial_count(displayType) > 0) {
    const int ndials = dial_count(displayType);
    if (ndials == 2)
        html += "<h4>Dual Dial Gauge Settings</h4><p style='color:#888;font-size:0.9em;margin:0 0 8px'>Two round gauges side by side, "
                "each set up on its own below. The highest and lowest are since that dial's Reset button was pressed.</p>";
    for (int u = 0; u < ndials; u++) {
    // Never set up (e.g. just chosen): show the defaults, saved with the page
    DialConfig d = *dial_cfg(&screen_configs[s], u);
    if (d.magic != DIAL_MAGIC) dial_config_defaults(&d);
    const String sid = u ? String(s) + "_1" : String(s);
    auto num = [&](const char* name, float v, const char* w = "80px") {
        char b[24];
        snprintf(b, sizeof(b), "%g", v);
        html += "<input name='" + String(name) + "_" + sid + "' type='number' step='any' value='" + String(b) +
                "' style='width:" + String(w) + "'>";
    };
    auto col = [&](const char* name, const char* label, const char* v) {
        html += "<label style='white-space:nowrap'>" + String(label) + " <input name='" + String(name) + "_" + sid +
                "' type='color' value='" + String(v[0] ? v : "#FFFFFF") + "'></label>";
    };
    auto chk = [&](uint8_t bit, const char* label, const char* tip) {
        html += "<label title='" + String(tip) + "'><input type='checkbox' name='dial_opt_" + String(bit) + "_" + sid +
                "' value='1'" + String((d.opts & bit) ? " checked" : "") + "> " + String(label) + "</label>";
    };
    auto sel = [&](const char* name, int cur, const char* const* opts, int n, int first = 0) {
        html += "<select name='" + String(name) + "_" + sid + "'>";
        for (int i = 0; i < n; i++)
            html += "<option value='" + String(first + i) + "'" + String(cur == first + i ? " selected" : "") + ">" +
                    String(opts[i]) + "</option>";
        html += "</select>";
    };
    const char* row = "<div style='margin-bottom:6px;display:flex;gap:6px 16px;flex-wrap:wrap;align-items:center;'>";

    if (ndials == 2) {
        html += "<div style='border-top:2px solid #cfd6e4;margin:" + String(u ? "18px" : "6px") + " 0 8px;padding-top:8px;'>"
                "<h4 style='margin:0 0 6px;'>" + String(u ? "Right Dial" : "Left Dial") + "</h4></div>";
    } else {
        html += "<h4>Dial Gauge Settings</h4>";
        html += "<p style='color:#888;font-size:0.9em;margin:0 0 8px'>A round gauge drawn on the screen: a scale with coloured sectors, "
                "a needle, the value in the middle, and markers at the highest and lowest value since its Reset button was pressed. "
                "<b>Use Defaults</b> sets everything to a good starting point (keeping the data field, label and range).</p>";
    }
    html += "<div style='margin-bottom:8px;'><label>Data Field: ";
    n2k_select(html, String(u ? "dial2_path_" : "number_path_") + String(s), dial_path(&screen_configs[s], u));
    html += "</label></div>";
    html += "<div style='margin-bottom:8px;'><label>Display Label (override): "
            "<input type='text' name='clabel_" + String(s) + "_" + String(u) + "' placeholder='e.g. G Load' value='";
    html += label_attr(g_custom_labels[s * LABEL_SLOTS + u]);
    html += "' style='width:40%;'></label> <small style='color:#888'>blank = the field's name</small></div>";
    html += "<div style='margin-bottom:8px;'>"; decimals_select(html, s, u); html += "</div>";
    html += "<div style='margin-bottom:12px;'><button type='button' class='tab-btn' style='padding:8px 18px;' onclick='dialDefaults(\"" + sid +
            "\")'>Use Defaults</button> <small style='color:#888'>then Apply to see it</small></div>";
    flushHtml();

    // Scale
    html += "<div class='icon-section' style='margin-bottom:12px;'><h5 style='margin:0 0 6px;'>Scale</h5>";
    html += row; html += "<label>Minimum: "; num("dial_min", d.min); html += "</label><label>Maximum: "; num("dial_max", d.max);
    html += "</label></div>";
    html += row; html += "<label>Needle angle at minimum: "; num("dial_amin", d.ang_min, "70px");
    html += "&deg;</label><label>at maximum: "; num("dial_amax", d.ang_max, "70px");
    html += "&deg;</label><label title='where 0 sits, if 0 is on the scale: the scale is even from the minimum to 0 and from 0 to the maximum. Blank = one even scale'>at zero: "
            "<input name='dial_azero_" + sid + "' type='number' step='1' value='" +
            (d.ang_zero == DIAL_ANGLE_AUTO ? String("") : String(d.ang_zero)) + "' placeholder='even' style='width:70px'>&deg;</label></div>";
    html += "<div style='margin:-2px 0 6px;'><small style='color:#888'>Angles in degrees: 0 = straight up, clockwise +, "
            "e.g. -135 to 135 (a 270&deg; dial). Zero: blank for an even scale; set it to bend the scale through 0 "
            "(e.g. a G meter, -2 to 4, with 1 at -90).</small></div>";
    html += row; html += "<label title='0 = automatic'>Numbered tick every: "; num("dial_major", d.major);
    html += "</label><label>Small ticks between: ";
    {
        static const char* const n10[10] = {"0","1","2","3","4","5","6","7","8","9"};
        sel("dial_minor", d.minor > 9 ? 4 : d.minor, n10, 10);
    }
    html += "</label><label>Scale decimals: ";
    {
        static const char* const dps[6] = {"Automatic","0","1","2","3","4"};
        sel("dial_sdp", d.scale_dp < 0 ? -1 : d.scale_dp, dps, 6, -1);
    }
    html += "</label>";
    chk(DIAL_OPT_NUMBERS, "Numbers on the scale", "numbers at the numbered ticks");
    html += "</div></div>";
    flushHtml();

    // Sectors
    html += "<div class='icon-section' style='margin-bottom:12px;'><h5 style='margin:0 0 6px;'>Coloured Sectors</h5>";
    for (int k = 0; k < DIAL_SECTORS; k++) {
        const String id = String(k) + "_" + sid;
        html += row;
        html += "<label><input type='checkbox' name='dial_son_" + id + "' value='1'" +
                String((d.sector_on & (1 << k)) ? " checked" : "") + "> Sector " + String(k + 1) + "</label>";
        char b[24];
        snprintf(b, sizeof(b), "%g", d.sector[k].from);
        html += "<label>From: <input name='dial_sfrom_" + id + "' type='number' step='any' value='" + String(b) + "' style='width:80px'></label>";
        snprintf(b, sizeof(b), "%g", d.sector[k].to);
        html += "<label>To: <input name='dial_sto_" + id + "' type='number' step='any' value='" + String(b) + "' style='width:80px'></label>";
        html += "<label>Color: <input name='dial_scol_" + id + "' type='color' value='" +
                String(d.sector[k].color[0] ? d.sector[k].color : "#F5C400") + "'></label>";
        html += "<label title='flash the alarm banner while the value is in this sector'><input type='checkbox' name='dial_sbuz_" + id +
                "' value='1'" + String((d.sector_buz & (1 << k)) ? " checked" : "") + "> Alarm</label></div>";
    }
    html += "<small style='color:#888'>Drawn on the scale's band, under the tick marks. "
            "Alarm: " + String(ALARM_HELP) + " while the value is in the sector.</small></div>";
    flushHtml();

    // Needle and value
    html += "<div class='icon-section' style='margin-bottom:12px;'><h5 style='margin:0 0 6px;'>Needle and Value</h5>";
    html += row;
    chk(DIAL_OPT_VALUE, "Value in the middle", "the reading in the disc at the centre");
    chk(DIAL_OPT_UNIT, "Unit under it", "");
    chk(DIAL_OPT_SECTOR_COL, "Value in its sector's colour", "the value takes the colour of the sector it is in");
    chk(DIAL_OPT_LABEL, ndials == 2 ? "Field name (above)" : "Field name (top left)", "");
    html += "</div>";
    html += row; html += "<label>Value size: ";
    { static const char* const vs[3] = {"Medium","Large","X-Large"}; sel("dial_vsize", d.value_size, vs, 3); }
    html += "</label><label>Centre disc: ";
    { static const char* const hs[3] = {"Small","Medium","Large"}; sel("dial_hub", d.hub_size, hs, 3); }
    html += "</label><label title='the needle follows the value smoothly rather than jumping'>Needle smoothing: ";
    { static const char* const sm[3] = {"Off","Light","Heavy"}; sel("dial_smooth", d.smoothing, sm, 3); }
    html += "</label></div></div>";
    flushHtml();

    // Peaks
    html += "<div class='icon-section' style='margin-bottom:12px;'><h5 style='margin:0 0 6px;'>Highest and Lowest</h5>";
    html += row;
    chk(DIAL_OPT_PEAK_MARKS, "Markers on the dial", "small pointers outside the dial at the highest and lowest value");
    chk(DIAL_OPT_PEAK_TEXT, "Their values, with a round Reset button", "");
    html += "<button type='button' style='padding:4px 12px;' onclick=\"fetch('/api/dial_reset?s=" + String(s) + "&u=" + String(u) +
            "',{method:'POST'})\">Reset now</button></div>"
            "<small style='color:#888'>Since the Reset button (on the screen or here) was last pressed, or the display started.</small></div>";
    flushHtml();

    // Colours
    html += "<div class='icon-section' style='margin-bottom:12px;'><h5 style='margin:0 0 6px;'>Colours</h5>";
    html += row;
    if (u == 0) col("dial_cbg", ndials == 2 ? "Screen background" : "Background", d.bg_color);
    col("dial_cface", "Face", d.face_color);
    html += "<label>Face opacity: <input name='dial_fopa_" + sid + "' type='number' min='0' max='100' step='5' value='" +
            String(d.face_opa > 100 ? 100 : d.face_opa) + "' style='width:60px'> %</label>";
    col("dial_cbezel", "Rim", d.bezel_color);
    col("dial_ctrack", "Scale band", d.track_color);
    html += "</div>";
    html += row;
    col("dial_ctick", "Ticks and numbers", d.tick_color);
    col("dial_cneedle", "Needle", d.needle_color);
    col("dial_cvalue", "Value", d.value_color);
    col("dial_chubc", "Centre disc", d.hub_color);
    html += "</div></div>";
    flushHtml();
    } // each dial
    } // end Dial / Dual Dial

    // ── Anchor Alarm config ───────────────────────────────────────────────
    if (displayType == DISPLAY_TYPE_ANCHOR) {
    html += "<h4>Anchor Alarm Settings</h4>";
    html += "<p style='color:#aaa;'>Use <b>Drop Here</b> on the display to set the anchor at the boat's position, and [&minus;]/[+] to adjust the alarm radius. To move the anchor, use the arrows and then the green tick. Arm/disarm the alarm with the ALARM button. To lift the anchor, tap <b>Anchor Set</b> twice: that turns the alarm off and clears the track.</p>";
    html += "<p style='color:#aaa;'>While the alarm is on, a red banner flashes over every screen if the boat leaves the circle or no GPS position arrives for 10 seconds. It also turns the screen back on. <b>This display has no buzzer, so the alarm makes no sound.</b></p>";
    html += "<p style='color:#aaa;'>GPS position is required (NMEA 2000 PGN 129025/129029). Track history is stored in RAM and lost on reboot.</p>";
    // Depth source — stored in number_path (unused for anchor display type)
    {
        html += "<div style='margin-bottom:8px;'><label>Depth display: ";
        n2k_select(html, "number_path_" + String(s), screen_configs[s].number_path);
        html += "</label></div>";
        label_input(html, s, 0, "D");
    }
    sources_section(html, s, DISPLAY_TYPE_ANCHOR);
    } // end displayType == DISPLAY_TYPE_ANCHOR
    flushHtml();

    // Send the entire fragment in one response with Content-Length.
    // lwIP handles flow control within its send window; iRAM usage is
    // bounded by TCP_SND_BUF (~5744 B) rather than accumulating across
    // every sendContent() call.
    // Connection: close prevents HTTP keep-alive pipelining, which can
    // confuse the synchronous single-client WebServer and cause truncated
    // responses (browser error: "Content-Length exceeds response body").
    esp_task_wdt_reset();
    config_server.sendHeader("Connection", "close");
    config_server.send(200, "text/html; charset=utf-8", html);
    html.clear();  // release PSRAM back to pool immediately
    // Do NOT rst_close_client() here — with Content-Length the browser
    // knows when the response ends and closes gracefully.  RST would
    // discard data still queued in the TCP send buffer for large responses.
    Serial.printf("[GAUGES] fragment s=%d complete, iRAM=%u\n", s,
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

    // Display switching is handled exclusively by /gauges/switch (called by
    // showScreenTab on every tab click).  Do NOT call ui_set_screen() here —
    // the background preloader also hits this endpoint for all screens, which
    // would cycle the display through every screen and leave it on the last one.

    // Keep WS paused — the 60-second g_config_page_last_seen watchdog
    // (or navigating away) will resume it.  Do NOT resume here;
    // the browser may fetch the next tab seconds later and we'd
    // be thrashing TCP buffers with reconnect/disconnect cycles.
}

void handle_save_gauges() {
    if (config_server.method() == HTTP_POST) {
        bool reboot_needed = false;
        // AJAX save sends only one screen's fields + save_screen=N
        int save_only = -1;
        if (config_server.hasArg("save_screen")) {
            save_only = config_server.arg("save_screen").toInt();
            if (save_only < 0 || save_only >= NUM_SCREENS) save_only = -1;
        }
        Serial.printf("[SAVE] POST args=%d, save_screen=%d\n", config_server.args(), save_only);
        int s_start = (save_only >= 0) ? save_only : 0;
        int s_end   = (save_only >= 0) ? save_only + 1 : NUM_SCREENS;
        for (int s = s_start; s < s_end; ++s) {
            for (int g = 0; g < 2; ++g) {
                int idx = s * 2 + g;
                // Save SignalK path
                String skpathKey = "skpath_" + String(s) + "_" + String(g);
                if (config_server.hasArg(skpathKey)) {
                    signalk_paths[idx] = config_server.arg(skpathKey);
                }
                // Save icon selection
                String iconKey = "icon_" + String(s) + "_" + String(g);
                String iconValue = config_server.arg(iconKey);
                iconValue.replace("S://", "S:/");
                while (iconValue.indexOf("//") != -1) iconValue.replace("//", "/");
                // Icon changes are now handled by hot-apply, no reboot needed
                strncpy(screen_configs[s].icon_paths[g], iconValue.c_str(), 127);
                screen_configs[s].icon_paths[g][127] = '\0';
                // Save icon position (does not require reboot)
                String ipKey = "iconpos_" + String(s) + "_" + String(g);
                if (config_server.hasArg(ipKey)) {
                    int ipos = config_server.arg(ipKey).toInt();
                    if (ipos < 0) ipos = 0; if (ipos > 3) ipos = 3;
                    screen_configs[s].icon_pos[g] = (uint8_t)ipos;
                }
                // Save per-screen background (only once per screen - do this in the g==0 block)
                if (g == 0) {
                    String bgKey = "bg_" + String(s);
                    if (config_server.hasArg(bgKey)) {
                        String bgValue = config_server.arg(bgKey);
                        bgValue.replace("S://", "S:/");
                        while (bgValue.indexOf("//") != -1) bgValue.replace("//", "/");
                        if (strncmp(screen_configs[s].background_path, bgValue.c_str(), 127) != 0) {
                            reboot_needed = true;
                        }
                        strncpy(screen_configs[s].background_path, bgValue.c_str(), 127);
                        screen_configs[s].background_path[127] = '\0';
                    }
                }
                // Save show_bottom setting (only once per screen, handled in g==0 path so it's read here too)
                if (g == 0) {
                    String sbKey = "showbottom_" + String(s);
                    uint8_t new_sb = config_server.hasArg(sbKey) ? 1 : 0;
                    // Do not force reboot on show_bottom changes; handle via hot-apply below.
                    screen_configs[s].show_bottom = new_sb;
                    
                    // Save display_type setting
                    String dtKey = "displaytype_" + String(s);
                    if (config_server.hasArg(dtKey)) {
                        screen_configs[s].display_type = config_server.arg(dtKey).toInt();
                        Serial.printf("[SAVE] screen %d display_type=%d\n", s, screen_configs[s].display_type);
                    } else {
                        Serial.printf("[SAVE] screen %d displaytype_%d MISSING from POST\n", s, s);
                    }
                    
                    // Save number display settings
                    String numberPathKey = "number_path_" + String(s);
                    if (config_server.hasArg(numberPathKey)) {
                        strncpy(screen_configs[s].number_path, config_server.arg(numberPathKey).c_str(), 127);
                        screen_configs[s].number_path[127] = '\0';
                    }

                    // Save compass heading source (radio button → number_path)
                    String compassHdgKey = "compass_hdg_src_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_COMPASS && config_server.hasArg(compassHdgKey)) {
                        strncpy(screen_configs[s].number_path, config_server.arg(compassHdgKey).c_str(), 127);
                        screen_configs[s].number_path[127] = '\0';
                        Serial.printf("[SAVE] screen %d compass path=%s\n", s, screen_configs[s].number_path);
                    }
                    
                    // Note: background is now in bg_image field (can be bin file path or "Custom Color")
                    // Only save number bg color for NUMBER screens — other types use
                    // their own field names (dual_bg_color, quad_bg_color, graph_bg_color)
                    String numberBgColorKey = "number_bg_color_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_NUMBER && config_server.hasArg(numberBgColorKey)) {
                        strncpy(screen_configs[s].number_bg_color, config_server.arg(numberBgColorKey).c_str(), 7);
                        screen_configs[s].number_bg_color[7] = '\0';
                    }
                    
                    String numberFontSizeKey = "number_font_size_" + String(s);
                    if (config_server.hasArg(numberFontSizeKey)) {
                        screen_configs[s].number_font_size = config_server.arg(numberFontSizeKey).toInt();
                    }
                    
                    String numberFontColorKey = "number_font_color_" + String(s);
                    if (config_server.hasArg(numberFontColorKey)) {
                        strncpy(screen_configs[s].number_font_color, config_server.arg(numberFontColorKey).c_str(), 7);
                        screen_configs[s].number_font_color[7] = '\0';
                    }
                    
                    // Save number display alarm thresholds (reuse gauge zone slots 0/1 and 0/2)
                    // Only for NUMBER screens — dual/quad reuse the same slots
                    if (screen_configs[s].display_type == DISPLAY_TYPE_NUMBER) {
                        String numLowThreshKey = "num_low_thresh_" + String(s);
                        if (config_server.hasArg(numLowThreshKey)) {
                            screen_configs[s].min[0][1] = config_server.arg(numLowThreshKey).toFloat();
                        }
                        screen_configs[s].buzzer[0][1] = config_server.hasArg("num_low_buz_" + String(s)) ? 1 : 0;

                        String numHighThreshKey = "num_high_thresh_" + String(s);
                        if (config_server.hasArg(numHighThreshKey)) {
                            screen_configs[s].max[0][2] = config_server.arg(numHighThreshKey).toFloat();
                        }
                        screen_configs[s].buzzer[0][2] = config_server.hasArg("num_high_buz_" + String(s)) ? 1 : 0;
                    }

                    // Save dual display alarm thresholds — only for DUAL screens
                    // Top:    min[0][1]/buzzer[0][1]=low,  max[0][2]/buzzer[0][2]=high
                    // Bottom: min[1][1]/buzzer[1][1]=low,  max[1][2]/buzzer[1][2]=high
                    if (screen_configs[s].display_type == DISPLAY_TYPE_DUAL) {
                        if (config_server.hasArg("dual_top_low_thresh_" + String(s)))
                            screen_configs[s].min[0][1] = config_server.arg("dual_top_low_thresh_" + String(s)).toFloat();
                        screen_configs[s].buzzer[0][1] = config_server.hasArg("dual_top_low_buz_" + String(s)) ? 1 : 0;
                        if (config_server.hasArg("dual_top_high_thresh_" + String(s)))
                            screen_configs[s].max[0][2] = config_server.arg("dual_top_high_thresh_" + String(s)).toFloat();
                        screen_configs[s].buzzer[0][2] = config_server.hasArg("dual_top_high_buz_" + String(s)) ? 1 : 0;
                        if (config_server.hasArg("dual_bot_low_thresh_" + String(s)))
                            screen_configs[s].min[1][1] = config_server.arg("dual_bot_low_thresh_" + String(s)).toFloat();
                        screen_configs[s].buzzer[1][1] = config_server.hasArg("dual_bot_low_buz_" + String(s)) ? 1 : 0;
                        if (config_server.hasArg("dual_bot_high_thresh_" + String(s)))
                            screen_configs[s].max[1][2] = config_server.arg("dual_bot_high_thresh_" + String(s)).toFloat();
                        screen_configs[s].buzzer[1][2] = config_server.hasArg("dual_bot_high_buz_" + String(s)) ? 1 : 0;
                    }

                    // Save dual display background color — only for DUAL screens
                    String dualBgColorKey = "dual_bg_color_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_DUAL && config_server.hasArg(dualBgColorKey)) {
                        strncpy(screen_configs[s].number_bg_color, config_server.arg(dualBgColorKey).c_str(), 7);
                        screen_configs[s].number_bg_color[7] = '\0';
                    }
                    
                    // Save dual display settings
                    String dualTopPathKey = "dual_top_path_" + String(s);
                    if (config_server.hasArg(dualTopPathKey)) {
                        strncpy(screen_configs[s].dual_top_path, config_server.arg(dualTopPathKey).c_str(), 127);
                        screen_configs[s].dual_top_path[127] = '\0';
                    }
                    
                    String dualTopFontSizeKey = "dual_top_font_size_" + String(s);
                    if (config_server.hasArg(dualTopFontSizeKey)) {
                        screen_configs[s].dual_top_font_size = config_server.arg(dualTopFontSizeKey).toInt();
                    }
                    
                    String dualTopFontColorKey = "dual_top_font_color_" + String(s);
                    if (config_server.hasArg(dualTopFontColorKey)) {
                        strncpy(screen_configs[s].dual_top_font_color, config_server.arg(dualTopFontColorKey).c_str(), 7);
                        screen_configs[s].dual_top_font_color[7] = '\0';
                    }
                    
                    String dualBottomPathKey = "dual_bottom_path_" + String(s);
                    if (config_server.hasArg(dualBottomPathKey)) {
                        strncpy(screen_configs[s].dual_bottom_path, config_server.arg(dualBottomPathKey).c_str(), 127);
                        screen_configs[s].dual_bottom_path[127] = '\0';
                        Serial.printf("[SAVE] dual_bottom_path_%d = '%s'\n", s, screen_configs[s].dual_bottom_path);
                    } else {
                        Serial.printf("[SAVE] dual_bottom_path_%d MISSING from POST\n", s);
                    }
                    
                    String dualBottomFontSizeKey = "dual_bottom_font_size_" + String(s);
                    if (config_server.hasArg(dualBottomFontSizeKey)) {
                        screen_configs[s].dual_bottom_font_size = config_server.arg(dualBottomFontSizeKey).toInt();
                    }
                    
                    String dualBottomFontColorKey = "dual_bottom_font_color_" + String(s);
                    if (config_server.hasArg(dualBottomFontColorKey)) {
                        strncpy(screen_configs[s].dual_bottom_font_color, config_server.arg(dualBottomFontColorKey).c_str(), 7);
                        screen_configs[s].dual_bottom_font_color[7] = '\0';
                    }
                    
                    // Save compass background color — only for COMPASS screens
                    String compassBgColorKey = "compass_bg_color_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_COMPASS && config_server.hasArg(compassBgColorKey)) {
                        strncpy(screen_configs[s].number_bg_color, config_server.arg(compassBgColorKey).c_str(), 7);
                        screen_configs[s].number_bg_color[7] = '\0';
                    }

                    // Save compass extra data fields (BL/BR) — uses compass_bl_*/compass_br_* form names
                    if (screen_configs[s].display_type == DISPLAY_TYPE_COMPASS) {
                        auto saveCompassField = [&](const char* pos, char* path, uint8_t& size, char* color) {
                            String pk = "compass_" + String(pos) + "_path_" + String(s);
                            if (config_server.hasArg(pk)) { strncpy(path, config_server.arg(pk).c_str(), 127); path[127] = '\0'; }
                            String sk = "compass_" + String(pos) + "_font_size_" + String(s);
                            if (config_server.hasArg(sk)) { size = config_server.arg(sk).toInt(); }
                            String ck = "compass_" + String(pos) + "_font_color_" + String(s);
                            if (config_server.hasArg(ck)) { strncpy(color, config_server.arg(ck).c_str(), 7); color[7] = '\0'; }
                        };
                        saveCompassField("bl", screen_configs[s].quad_bl_path, screen_configs[s].quad_bl_font_size, screen_configs[s].quad_bl_font_color);
                        saveCompassField("br", screen_configs[s].quad_br_path, screen_configs[s].quad_br_font_size, screen_configs[s].quad_br_font_color);
                    }
                    
                    // Save wind screen settings — only for WIND screens (shares quad_bl/br fields with Compass)
                    if (screen_configs[s].display_type == DISPLAY_TYPE_WIND) {
                        String bgk = "wind_bg_color_" + String(s);
                        if (config_server.hasArg(bgk)) {
                            strncpy(screen_configs[s].number_bg_color, config_server.arg(bgk).c_str(), 7);
                            screen_configs[s].number_bg_color[7] = '\0';
                        }
                        // No font size: the bottom fields only fit the small font
                        auto saveWindField = [&](const char* pos, char* path, char* color) {
                            String pk = "wind_" + String(pos) + "_path_" + String(s);
                            if (config_server.hasArg(pk)) { String v = config_server.arg(pk); v.trim(); strncpy(path, v.c_str(), 127); path[127] = '\0'; }
                            String ck = "wind_" + String(pos) + "_font_color_" + String(s);
                            if (config_server.hasArg(ck)) { strncpy(color, config_server.arg(ck).c_str(), 7); color[7] = '\0'; }
                        };
                        saveWindField("bl", screen_configs[s].quad_bl_path, screen_configs[s].quad_bl_font_color);
                        saveWindField("br", screen_configs[s].quad_br_path, screen_configs[s].quad_br_font_color);
                    }

                    // Data sources (Wind, AIS, Position, Anchor, Attitude). The
                    // default field is stored as "" so it keeps meaning "the default".
                    {
                        int count;
                        const SrcSlot* sl = screen_src_slots(screen_configs[s].display_type, &count);
                        for (int k = 0; sl && k < count; k++) {
                            String key = "src_" + String(s) + "_" + String(k);
                            if (!config_server.hasArg(key)) continue;
                            String v = config_server.arg(key);
                            v.trim();
                            if (v == String((int)sl[k].def)) v = "";
                            strncpy(screen_configs[s].src_path[k], v.c_str(), 127);
                            screen_configs[s].src_path[k][127] = '\0';
                        }
                    }

                    // Decimals per value slot (Single, Dual, Quad / Hex / Octo, Navigation)
                    for (int slot = 0; slot < VALUE_SLOTS; slot++) {
                        String key = "vdp_" + String(s) + "_" + String(slot);
                        if (!config_server.hasArg(key)) continue;
                        int v = config_server.arg(key).toInt();
                        screen_set_value_decimals(&screen_configs[s], slot,
                            (uint8_t)((v < 0 || v > VALUE_DECIMALS_MAX + 1) ? 0 : v));
                    }

                    // Save Navigation screen fields — only for Navigation screens
                    if (screen_configs[s].display_type == DISPLAY_TYPE_NAV) {
                        ScreenConfig* nc = &screen_configs[s];
                        for (int k = 0; k < NAV_FIELD_COUNT; k++) {
                            String id = String(k) + "_" + String(s);
                            if (config_server.hasArg("nav_path_" + id)) {
                                String v = config_server.arg("nav_path_" + id);
                                v.trim();
                                char* p = nav_field_path(nc, k);
                                strncpy(p, v.c_str(), 127);
                                p[127] = '\0';
                                // "+" prefix: sent with the field's settings (an
                                // unticked box isn't sent, so it's read as off)
                                nav_set_field_plus_sign(nc, k, k != NAV_HEADING &&
                                                        config_server.hasArg("nav_sign_" + id));
                            }
                            if (config_server.hasArg("nav_color_" + id)) {
                                char* c = nav_field_color(nc, k);
                                strncpy(c, config_server.arg("nav_color_" + id).c_str(), 7);
                                c[7] = '\0';
                            }
                            if (k < 2 && config_server.hasArg("nav_range_" + id)) {
                                float r = config_server.arg("nav_range_" + id).toFloat();
                                nc->nav_range[k] = (isnan(r) || r < 0) ? 0.0f : r;
                                // Tape graph (sent with the tape's settings; an
                                // unticked box isn't sent, so it's read as off)
                                nc->nav_graph_on[k] = config_server.hasArg("nav_gon_" + id) ? 1 : 0;
                                uint8_t gopts = 0;
                                for (uint8_t bit : {(uint8_t)NAV_GRAPH_CENTRE_LINE, (uint8_t)NAV_GRAPH_CURRENT_LINE})
                                    if (config_server.hasArg("nav_gopt_" + String(bit) + "_" + id)) gopts |= bit;
                                int st = config_server.hasArg("nav_gstat_" + id) ? config_server.arg("nav_gstat_" + id).toInt()
                                                                                 : nav_graph_stat(nc->nav_graph_opts[k]);
                                if (st < 0 || st >= NAV_STAT_COUNT) st = NAV_STAT_NONE;
                                gopts |= (uint8_t)(st << NAV_GRAPH_STAT_SHIFT);
                                nc->nav_graph_opts[k] = gopts;
                                if (config_server.hasArg("nav_grange_" + id)) {
                                    int gr = config_server.arg("nav_grange_" + id).toInt();
                                    nc->nav_graph_range[k] = (uint8_t)((gr < 0 || gr > 5) ? GRAPH_TIME_1M : gr);
                                }
                                if (config_server.hasArg("nav_gcol_" + id)) {
                                    strncpy(nc->nav_graph_color[k], config_server.arg("nav_gcol_" + id).c_str(), 7);
                                    nc->nav_graph_color[k][7] = '\0';
                                }
                            }
                        }
                        for (int k = NAV_ADI_TL; k <= NAV_ADI_BR; k++) {   // corner sizes
                            String key = "nav_csize_" + String(k) + "_" + String(s);
                            if (!config_server.hasArg(key)) continue;
                            int v = config_server.arg(key).toInt();
                            nc->nav_corner_size[k - NAV_ADI_TL] = (uint8_t)((v < 0 || v > 2) ? 0 : v);
                        }
                        for (int k = 0; k < 2; k++) {        // pitch, roll
                            String key = "nav_att_path_" + String(k) + "_" + String(s);
                            if (!config_server.hasArg(key)) continue;
                            String v = config_server.arg(key);
                            v.trim();
                            strncpy(nc->nav_att_path[k], v.c_str(), 127);
                            nc->nav_att_path[k][127] = '\0';
                        }
                        if (config_server.hasArg("nav_grid_" + String(s))) {   // ground grid
                            int v = config_server.arg("nav_grid_" + String(s)).toInt();
                            nc->nav_grid = (v & NAV_GRID_ON) ? (uint8_t)(v & (NAV_GRID_ON | NAV_GRID_MOVE)) : 0;
                        }
                        if (config_server.hasArg("nav_gspread_" + String(s))) {
                            int v = config_server.arg("nav_gspread_" + String(s)).toInt();
                            nc->nav_grid_spread = (uint8_t)(v < 0 ? 0 : v > 100 ? 100 : v);
                        }
                        if (config_server.hasArg("nav_gtile_" + String(s))) {
                            int v = config_server.arg("nav_gtile_" + String(s)).toInt();
                            nc->nav_grid_tile = (uint8_t)(v < 25 ? 25 : v > 250 ? 250 : v);
                        }
                    }

                    // Save Dial settings — only for Dial screens, and only if the
                    // page had them (unticked boxes aren't sent: read as off)
                    for (int u = 0; u < dial_count(screen_configs[s].display_type); u++) {
                        const String sid = u ? String(s) + "_1" : String(s);
                        if (!config_server.hasArg("dial_min_" + sid)) continue;
                        DialConfig& d = *dial_cfg(&screen_configs[s], u);
                        if (d.magic != DIAL_MAGIC) dial_config_defaults(&d);
                        if (u == 1 && config_server.hasArg("dial2_path_" + String(s))) {
                            String v = config_server.arg("dial2_path_" + String(s));
                            v.trim();
                            strncpy(screen_configs[s].dial2_path, v.c_str(), 127);
                            screen_configs[s].dial2_path[127] = '\0';
                        }
                        auto arg = [&](const char* k) { return config_server.arg(String(k) + "_" + sid); };
                        auto has = [&](const char* k) { return config_server.hasArg(String(k) + "_" + sid); };
                        auto fnum = [&](const char* k, float def) {
                            if (!has(k)) return def;
                            String v = arg(k); v.trim();
                            if (!v.length()) return def;
                            float f = v.toFloat();
                            return isfinite(f) ? f : def;
                        };
                        auto inum = [&](const char* k, int def, int lo, int hi) {
                            if (!has(k)) return def;
                            String v = arg(k); v.trim();
                            if (!v.length()) return def;
                            int i = v.toInt();
                            return i < lo ? lo : i > hi ? hi : i;
                        };
                        auto colr = [&](const char* k, char* dst) {
                            if (!has(k)) return;
                            String v = arg(k);
                            if (v.length() == 7 && v[0] == '#') { strncpy(dst, v.c_str(), 7); dst[7] = '\0'; }
                        };
                        float lo = fnum("dial_min", d.min), hi = fnum("dial_max", d.max);
                        if (!(hi > lo)) hi = lo + 1.0f;               // keep the scale usable
                        d.min = lo; d.max = hi;
                        d.ang_min = (int16_t)inum("dial_amin", d.ang_min, -360, 360);
                        d.ang_max = (int16_t)inum("dial_amax", d.ang_max, -360, 360);
                        {   // blank = an even scale
                            String z = arg("dial_azero"); z.trim();
                            d.ang_zero = z.length() ? (int16_t)inum("dial_azero", 0, -360, 360) : (int16_t)DIAL_ANGLE_AUTO;
                        }
                        float major = fnum("dial_major", d.major);
                        d.major = major > 0.0f ? major : 0.0f;
                        d.minor = (uint8_t)inum("dial_minor", d.minor, 0, 9);
                        d.scale_dp = (int8_t)inum("dial_sdp", d.scale_dp, -1, 4);
                        d.value_size = (uint8_t)inum("dial_vsize", d.value_size, 0, 2);
                        d.hub_size = (uint8_t)inum("dial_hub", d.hub_size, 0, 2);
                        d.smoothing = (uint8_t)inum("dial_smooth", d.smoothing, 0, 2);
                        d.face_opa = (uint8_t)inum("dial_fopa", d.face_opa, 0, 100);
                        uint8_t opts = 0;
                        for (uint8_t bit : {(uint8_t)DIAL_OPT_VALUE, (uint8_t)DIAL_OPT_UNIT, (uint8_t)DIAL_OPT_PEAK_MARKS,
                                            (uint8_t)DIAL_OPT_PEAK_TEXT, (uint8_t)DIAL_OPT_SECTOR_COL,
                                            (uint8_t)DIAL_OPT_NUMBERS, (uint8_t)DIAL_OPT_LABEL})
                            if (config_server.hasArg("dial_opt_" + String(bit) + "_" + sid)) opts |= bit;
                        d.opts = opts;
                        d.sector_on = 0;
                        d.sector_buz = 0;
                        for (int k = 0; k < DIAL_SECTORS; k++) {
                            const String id = String(k) + "_" + sid;
                            if (config_server.hasArg("dial_son_" + id)) d.sector_on |= (uint8_t)(1 << k);
                            if (config_server.hasArg("dial_sbuz_" + id)) d.sector_buz |= (uint8_t)(1 << k);
                            String f = config_server.arg("dial_sfrom_" + id), t = config_server.arg("dial_sto_" + id);
                            f.trim(); t.trim();
                            if (f.length()) d.sector[k].from = f.toFloat();
                            if (t.length()) d.sector[k].to = t.toFloat();
                            String c = config_server.arg("dial_scol_" + id);
                            if (c.length() == 7 && c[0] == '#') { strncpy(d.sector[k].color, c.c_str(), 7); d.sector[k].color[7] = '\0'; }
                        }
                        colr("dial_cbg", d.bg_color);
                        colr("dial_cface", d.face_color);
                        colr("dial_cbezel", d.bezel_color);
                        colr("dial_ctrack", d.track_color);
                        colr("dial_ctick", d.tick_color);
                        colr("dial_cneedle", d.needle_color);
                        colr("dial_cvalue", d.value_color);
                        colr("dial_chubc", d.hub_color);
                        d.magic = DIAL_MAGIC;
                    }

                    // Save Quad / Hex / Octo values — only for those screens (the
                    // Compass and Wind screens share the quad_bl/br fields)
                    {
                        int mvCount = multi_value_count(screen_configs[s].display_type);
                        ScreenConfig* mc = &screen_configs[s];
                        for (int k = 0; k < mvCount; k++) {
                            String id = String(k) + "_" + String(s);
                            if (config_server.hasArg("mv_path_" + id)) {
                                char* path = multi_slot_path(mc, k);
                                strncpy(path, config_server.arg("mv_path_" + id).c_str(), 127);
                                path[127] = '\0';
                            }
                            if (config_server.hasArg("mv_font_size_" + id)) {
                                int fs = config_server.arg("mv_font_size_" + id).toInt();
                                *multi_slot_font_size(mc, k) = (uint8_t)(fs < 0 ? 0 : fs > 4 ? 4 : fs);
                            }
                            if (config_server.hasArg("mv_font_color_" + id)) {
                                char* col = multi_slot_font_color(mc, k);
                                strncpy(col, config_server.arg("mv_font_color_" + id).c_str(), 7);
                                col[7] = '\0';
                            }
                            // Thresholds keep their value if the field wasn't sent;
                            // an unticked box isn't sent, so it's read as off.
                            float lo = config_server.hasArg("mv_low_thresh_" + id)
                                     ? config_server.arg("mv_low_thresh_" + id).toFloat() : multi_slot_low(mc, k);
                            float hi = config_server.hasArg("mv_high_thresh_" + id)
                                     ? config_server.arg("mv_high_thresh_" + id).toFloat() : multi_slot_high(mc, k);
                            multi_slot_set_alarms(mc, k, lo, config_server.hasArg("mv_low_buz_" + id),
                                                  hi, config_server.hasArg("mv_high_buz_" + id));
                        }
                        if (mvCount > 0 && config_server.hasArg("mv_bg_color_" + String(s))) {
                            strncpy(mc->number_bg_color, config_server.arg("mv_bg_color_" + String(s)).c_str(), 7);
                            mc->number_bg_color[7] = '\0';
                        }
                    }

                    // Save gauge+number display settings
                    String gaugeNumCenterPathKey = "gauge_num_center_path_" + String(s);
                    if (config_server.hasArg(gaugeNumCenterPathKey)) {
                        strncpy(screen_configs[s].gauge_num_center_path, config_server.arg(gaugeNumCenterPathKey).c_str(), 127);
                        screen_configs[s].gauge_num_center_path[127] = '\0';
                    }
                    
                    String gaugeNumCenterFontSizeKey = "gauge_num_center_font_size_" + String(s);
                    if (config_server.hasArg(gaugeNumCenterFontSizeKey)) {
                        screen_configs[s].gauge_num_center_font_size = config_server.arg(gaugeNumCenterFontSizeKey).toInt();
                    }
                    
                    String gaugeNumCenterFontColorKey = "gauge_num_center_font_color_" + String(s);
                    if (config_server.hasArg(gaugeNumCenterFontColorKey)) {
                        strncpy(screen_configs[s].gauge_num_center_font_color, config_server.arg(gaugeNumCenterFontColorKey).c_str(), 7);
                        screen_configs[s].gauge_num_center_font_color[7] = '\0';
                    }

                    // Save gauge+number center alarm thresholds — only for GAUGE_NUMBER screens
                    // min[1][1]/buzzer[1][1]=low, max[1][2]/buzzer[1][2]=high
                    if (screen_configs[s].display_type == DISPLAY_TYPE_GAUGE_NUMBER) {
                        if (config_server.hasArg("gnum_low_thresh_" + String(s)))
                            screen_configs[s].min[1][1] = config_server.arg("gnum_low_thresh_" + String(s)).toFloat();
                        screen_configs[s].buzzer[1][1] = config_server.hasArg("gnum_low_buz_" + String(s)) ? 1 : 0;
                        if (config_server.hasArg("gnum_high_thresh_" + String(s)))
                            screen_configs[s].max[1][2] = config_server.arg("gnum_high_thresh_" + String(s)).toFloat();
                        screen_configs[s].buzzer[1][2] = config_server.hasArg("gnum_high_buz_" + String(s)) ? 1 : 0;
                    }
                    
                    // Graph chart type
                    String graphChartTypeKey = "graph_chart_type_" + String(s);
                    if (config_server.hasArg(graphChartTypeKey)) {
                        screen_configs[s].graph_chart_type = config_server.arg(graphChartTypeKey).toInt();
                    }
                    
                    // Graph time range
                    String graphTimeRangeKey = "graph_time_range_" + String(s);
                    if (config_server.hasArg(graphTimeRangeKey)) {
                        screen_configs[s].graph_time_range = config_server.arg(graphTimeRangeKey).toInt();
                    }
                    
                    // Graph background color — only for GRAPH screens
                    String graphBgColorKey = "graph_bg_color_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_GRAPH && config_server.hasArg(graphBgColorKey)) {
                        strncpy(screen_configs[s].number_bg_color, config_server.arg(graphBgColorKey).c_str(), 7);
                        screen_configs[s].number_bg_color[7] = '\0';
                    }

                    // Graph first series path — only apply for GRAPH screens to avoid
                    // overwriting NUMBER section's number_path on non-graph screens.
                    String graphPath1Key = "graph_path_1_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_GRAPH && config_server.hasArg(graphPath1Key)) {
                        strncpy(screen_configs[s].number_path, config_server.arg(graphPath1Key).c_str(), 127);
                        screen_configs[s].number_path[127] = '\0';
                    }

                    // Graph first series colour — only apply for GRAPH screens to avoid
                    // overwriting NUMBER section's number_font_color on non-graph screens.
                    String graphColor1Key = "graph_color_1_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_GRAPH && config_server.hasArg(graphColor1Key)) {
                        strncpy(screen_configs[s].number_font_color, config_server.arg(graphColor1Key).c_str(), 7);
                        screen_configs[s].number_font_color[7] = '\0';
                    }

                    // Graph second series path
                    String graphPath2Key = "graph_path_2_" + String(s);
                    if (config_server.hasArg(graphPath2Key)) {
                        strncpy(screen_configs[s].graph_path_2, config_server.arg(graphPath2Key).c_str(), 127);
                        screen_configs[s].graph_path_2[127] = '\0';
                    }
                    
                    // Graph second series color
                    String graphColor2Key = "graph_color_2_" + String(s);
                    if (config_server.hasArg(graphColor2Key)) {
                        strncpy(screen_configs[s].graph_color_2, config_server.arg(graphColor2Key).c_str(), 7);
                        screen_configs[s].graph_color_2[7] = '\0';
                    }

                    // Position coord format — only apply for POSITION screens to avoid
                    // overwriting NUMBER section's number_font_size on non-position screens.
                    String posCoordFmtKey = "pos_coord_format_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_POSITION && config_server.hasArg(posCoordFmtKey)) {
                        screen_configs[s].number_font_size = (uint8_t)config_server.arg(posCoordFmtKey).toInt();
                    }

                    // Position display colours
                    String posLatlonColorKey = "pos_latlon_color_" + String(s);
                    if (config_server.hasArg(posLatlonColorKey)) {
                        strncpy(screen_configs[s].pos_latlon_color, config_server.arg(posLatlonColorKey).c_str(), 7);
                        screen_configs[s].pos_latlon_color[7] = '\0';
                    }
                    String posTimeColorKey = "pos_time_color_" + String(s);
                    if (config_server.hasArg(posTimeColorKey)) {
                        strncpy(screen_configs[s].pos_time_color, config_server.arg(posTimeColorKey).c_str(), 7);
                        screen_configs[s].pos_time_color[7] = '\0';
                    }
                    String posDividerColorKey = "pos_divider_color_" + String(s);
                    if (config_server.hasArg(posDividerColorKey)) {
                        strncpy(screen_configs[s].pos_divider_color, config_server.arg(posDividerColorKey).c_str(), 7);
                        screen_configs[s].pos_divider_color[7] = '\0';
                    }
                    // Position background colour — only apply for POSITION screens to avoid
                    // overwriting NUMBER section's number_bg_color on non-position screens.
                    String posBgColorKey = "pos_bg_color_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_POSITION && config_server.hasArg(posBgColorKey)) {
                        strncpy(screen_configs[s].number_bg_color, config_server.arg(posBgColorKey).c_str(), 7);
                        screen_configs[s].number_bg_color[7] = '\0';
                    }

                    // AIS range — only apply for AIS screens to avoid overwriting
                    // graph_time_range on non-AIS screens.
                    String aisRangeKey = "ais_range_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_AIS && config_server.hasArg(aisRangeKey)) {
                        screen_configs[s].graph_time_range = (uint8_t)config_server.arg(aisRangeKey).toInt();
                    }

                    // AIS background colour — only apply for AIS screens
                    String aisBgColorKey = "ais_bg_color_" + String(s);
                    if (screen_configs[s].display_type == DISPLAY_TYPE_AIS && config_server.hasArg(aisBgColorKey)) {
                        strncpy(screen_configs[s].number_bg_color, config_server.arg(aisBgColorKey).c_str(), 7);
                        screen_configs[s].number_bg_color[7] = '\0';
                    }
                }
                // Only process zone settings if the first zone field is in the form
                // (gauges hidden by display type won't submit their zone fields)
                String firstZoneKey = "mnv" + String(s) + String(g) + "1";
                // Only save gauge zones for actual gauge screens.
                // NUMBER, DUAL, QUAD screens reuse these slots for alarm thresholds;
                // saving the (hidden) gauge form fields would overwrite those values.
                if (config_server.hasArg(firstZoneKey) &&
                    (screen_configs[s].display_type == DISPLAY_TYPE_GAUGE ||
                     (screen_configs[s].display_type == DISPLAY_TYPE_GAUGE_NUMBER && g == 0))) {   // g 1: centre alarm limits
                    for (int i = 1; i <= 4; ++i) {
                        String minKey = "mnv" + String(s) + String(g) + String(i);
                        String maxKey = "mxv" + String(s) + String(g) + String(i);
                        String colorKey = "clr" + String(s) + String(g) + String(i);
                        String transKey = "trn" + String(s) + String(g) + String(i);
                        screen_configs[s].min[g][i] = config_server.arg(minKey).toFloat();
                        screen_configs[s].max[g][i] = config_server.arg(maxKey).toFloat();
                        strncpy(screen_configs[s].color[g][i], config_server.arg(colorKey).c_str(), 7);
                        screen_configs[s].color[g][i][7] = '\0';
                        screen_configs[s].transparent[g][i] = config_server.hasArg(transKey) ? 1 : 0;
                        String buzKey = "bzr" + String(s) + String(g) + String(i);
                        screen_configs[s].buzzer[g][i] = config_server.hasArg(buzKey) ? 1 : 0;
                    }
                }
                // Only process calibration data if the angle fields are actually in the form
                // (gauges hidden by display type won't submit their fields)
                String firstAngleKey = "angle_" + String(s) + "_" + String(g) + "_0";
                if (config_server.hasArg(firstAngleKey)) {
                    for (int p = 0; p < 5; ++p) {
                        String angleKey = "angle_" + String(s) + "_" + String(g) + "_" + String(p);
                        String valueKey = "value_" + String(s) + "_" + String(g) + "_" + String(p);
                        gauge_cal[s][g][p].angle = config_server.arg(angleKey).toInt();
                        gauge_cal[s][g][p].value = config_server.arg(valueKey).toFloat();
                    }
                }
            }
        }

        // Sync gauge_cal → screen_configs.cal before SD/NVS writes.
        // The form values were written to gauge_cal above, but screen_configs.cal
        // still holds the old values. Without this copy the calibration angles
        // are silently lost when saving to SD.
        for (int s = 0; s < NUM_SCREENS; ++s)
            for (int g = 0; g < 2; ++g)
                for (int p = 0; p < 5; ++p)
                    screen_configs[s].cal[g][p] = gauge_cal[s][g][p];

        // Debug: dump quad/dual bottom paths before SD write
        for (int s = s_start; s < s_end; ++s) {
            Serial.printf("[PRE-SD] s=%d quad: tl='%s' tr='%s' bl='%s' br='%s'\n", s,
                screen_configs[s].quad_tl_path, screen_configs[s].quad_tr_path,
                screen_configs[s].quad_bl_path, screen_configs[s].quad_br_path);
            Serial.printf("[PRE-SD] s=%d dual: top='%s' bottom='%s'\n", s,
                screen_configs[s].dual_top_path, screen_configs[s].dual_bottom_path);
        }

        // Attempt to write per-screen binary configs to SD immediately so toggles
        // (like show_bottom) persist even if NVS writes fail or are delayed.
        //
        // iRAM strategy: pause_signalk_ws() disconnects the WS (freeing ~22 KB WS
        // receive buffer) before every SD write block. This is called here in the
        // save handler — not just in handle_gauges_page() — because the WS reconnects
        // seconds after each save so subsequent saves arrive with iRAM already low.
        // Pausing here guarantees ~22 KB headroom for SDMMC DMA on every save.
        // A short yield after the pause lets lwIP free any remaining TCP buffers.
        pause_signalk_ws();
        pause_n2k_updates();
        {
            const size_t IRAM_MIN_FOR_SD = 20 * 1024;
            size_t iram_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
            if (iram_free < IRAM_MIN_FOR_SD) {
                Serial.printf("[SD SAVE] iRAM still low after WS pause (%u B), yielding...\n", iram_free);
                Serial.flush();
                for (int w = 0; w < 20; w++) {  // up to 1s
                    vTaskDelay(pdMS_TO_TICKS(50));
                    esp_task_wdt_reset();
                    iram_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
                    if (iram_free >= IRAM_MIN_FOR_SD) break;
                }
                Serial.printf("[SD SAVE] iRAM after yield: %u B\n", iram_free);
                Serial.flush();
            }
        }
        // Verify SD is still mounted; attempt remount if needed.
        // Once a remount fails, skip all future attempts this boot to avoid
        // blocking the save handler with multi-hundred-ms SD init timeouts.
        static bool sd_permanently_absent = false;
        bool sd_available = true;
        if (sd_permanently_absent) {
            sd_available = false;
        } else if (SD_MMC.cardType() == CARD_NONE) {
            Serial.println("[SD SAVE] Card not mounted, attempting remount...");
            SD_MMC.end();
            if (!SD_MMC.begin("/sdcard", true)) {
                Serial.println("[SD SAVE] Remount failed, falling back to NVS");
                sd_permanently_absent = true;
                sd_available = false;
            }
        }
        // Parse custom display labels (one text field per slot per screen) and
        // save them to NVS, whether or not there's an SD card.
        {
            bool labels_changed = false;
            for (int s = s_start; s < s_end; ++s) {
                for (int slot = 0; slot < LABEL_SLOTS; ++slot) {
                    String key = "clabel_" + String(s) + "_" + String(slot);
                    if (config_server.hasArg(key)) {
                        String v = config_server.arg(key);
                        v.replace("\r", ""); v.replace("\n", ""); v.replace("\x1f", "");
                        v.trim();
                        if (v != g_custom_labels[s * LABEL_SLOTS + slot]) {
                            g_custom_labels[s * LABEL_SLOTS + slot] = v;
                            labels_changed = true;
                        }
                    }
                }
            }
            if (labels_changed) save_custom_labels_nvs();
        }
        int sd_ok_count = 0;
        bool sd_all_ok = false;
        if (sd_available) {
        if (!SD_MMC.exists("/config")) SD_MMC.mkdir("/config");
        // Batch write: all screens in one file — 3 FAT ops instead of 15
        {
            size_t total = sizeof(ScreenConfig) * NUM_SCREENS;
            File sf;
            for (int retry = 0; retry < 3 && !sf; retry++) {
                if (retry > 0) { vTaskDelay(pdMS_TO_TICKS(50)); esp_task_wdt_reset(); }
                sf = SD_MMC.open("/config/screens.bin.tmp", FILE_WRITE);
            }
            if (sf) {
                size_t wrote = sf.write((const uint8_t *)screen_configs, total);
                sf.flush();
                sf.close();
                if (wrote == total) {
                    SD_MMC.remove("/config/screens.bin");  // remove old only after full write
                    SD_MMC.rename("/config/screens.bin.tmp", "/config/screens.bin");  // atomic replace
                    Serial.printf("[SD SAVE] Wrote /config/screens.bin -> %u bytes\n", (unsigned)wrote);
                    sd_ok_count = NUM_SCREENS;
                } else {
                    SD_MMC.remove("/config/screens.bin.tmp");  // discard partial; original intact
                    Serial.printf("[SD SAVE] Short write /config/screens.bin -> %u/%u B, original preserved\n",
                                  (unsigned)wrote, (unsigned)total);
                }
            } else {
                Serial.println("[SD SAVE] Failed to open /config/screens.bin.tmp for writing");
            }
        }
        sd_all_ok = (sd_ok_count == NUM_SCREENS);
        if (sd_all_ok) Serial.printf("[SD SAVE] All %d screens OK, skipping NVS blob writes\n", NUM_SCREENS);

        // Save SignalK gauge paths to SD so they persist without NVS writes.
        // save_preferences() writes 21 NVS keys (ssid, pw, skpaths×10, etc.) causing
        // NVS page-cache iRAM growth (~400 bytes per save). Instead write skpaths to
        // an SD text file (one path per line) and skip save_preferences() entirely
        // when SD is healthy. WiFi/device settings don't change on this page.
        if (sd_all_ok) {
            File spf;
            for (int retry = 0; retry < 3 && !spf; retry++) {
                if (retry > 0) { vTaskDelay(pdMS_TO_TICKS(50)); esp_task_wdt_reset(); }
                spf = SD_MMC.open("/config/signalk_paths.tmp", FILE_WRITE);
            }
            if (spf) {
                for (int i = 0; i < NUM_SCREENS * 2; ++i) {
                    spf.println(signalk_paths[i]);
                }
                spf.flush();
                spf.close();
                SD_MMC.remove("/config/signalk_paths.txt");
                SD_MMC.rename("/config/signalk_paths.tmp", "/config/signalk_paths.txt");
                Serial.println("[SD SAVE] Wrote /config/signalk_paths.txt");
            } else {
                Serial.println("[SD SAVE] Failed to write /config/signalk_paths.txt — falling back to NVS");
                sd_all_ok = false;  // trigger NVS save below
            }
        }
        // Custom display labels were parsed and saved to NVS above; SD copy too
        if (sd_all_ok) {
            File lf = SD_MMC.open("/config/screen_labels.tmp", FILE_WRITE);
            if (lf) {
                for (int i = 0; i < NUM_SCREENS * LABEL_SLOTS; ++i) lf.println(g_custom_labels[i]);
                lf.flush(); lf.close();
                SD_MMC.remove("/config/screen_labels12.txt");
                SD_MMC.rename("/config/screen_labels.tmp", "/config/screen_labels12.txt");
                Serial.println("[SD SAVE] Wrote /config/screen_labels8.txt");
            }
        }
        } // end if (sd_available)
        if (!sd_all_ok) {
            // SD failed: fall back to full NVS persist
            save_preferences(false);
        } else {
            // SD succeeded: persist WiFi/device settings to NVS, skip screen
            // blobs for now; screen_config_nvs_sync() copies them later
            save_preferences(true);
            screens_nvs_mark_dirty();
        }

        // Do NOT schedule WS resume here — the user is still on the config page
        // and will immediately re-pause WS when clicking another tab.  Resuming
        // creates a connect→disconnect cycle whose TIME_WAIT PCBs consume hidden
        // iRAM and crash the next fragment.  The 10-second idle watchdog in loop()
        // resumes WS automatically once the user stops accessing the config page.
        // Note: fetch_all_metadata() intentionally NOT called here — it makes blocking
        // HTTP requests (up to 1.5s each × many paths) which causes WDT on Core 1.
        // Metadata is fetched automatically on WS connect (wsEvent WStype_CONNECTED).

        // Defer LVGL rebuild to loop() — never call apply_all_screen_visuals() from
        // inside handleClient(). Doing so modifies LVGL objects (lv_obj_del/create)
        // from the HTTP handler, which races with the display DMA flush and corrupts
        // the heap after repeated page-builds, causing LoadProhibited crashes.
        g_pending_visual_apply = true;
        // Only mark the screen(s) that were actually saved — rebuilding all 5
        // wastes iRAM on SD background-image DMA reads for unchanged screens.
        if (save_only >= 0) {
            g_screens_need_apply[save_only] = true;
        } else {
            for (int i = 0; i < 5; i++) g_screens_need_apply[i] = true;
        }
        skip_next_load_preferences = true;

        // Keep the config-page idle watchdog alive so the 60-second auto-resume
        // doesn't fire while the user is still editing after a save.
        g_config_page_last_seen = millis();

        // Return tiny JSON — browser stays on the same page (AJAX save).
        config_server.sendHeader("Connection", "close");
        config_server.send(200, "application/json", "{\"ok\":true}");
        return;
    } else {
        config_server.send(405, "text/plain", "Method Not Allowed");
    }
}

// ── Data Sources page ────────────────────────────────────────────────
// Which NMEA 2000 device each value comes from, refreshed every 2 s

static String json_escape(const String& in);

// [[name, value, device, instance, seconds ago, other device, its instance], ...]
// other device: one sending the same field, not used; -1 = none lately
static void handle_n2k_sources() {
    String j;
    j.reserve(8192);
    j = "[";
    for (N2kField f : n2k_all_fields) {
        N2kSourceLock l;
        if (!n2k_field_source(f, &l)) continue;
        const uint32_t now = millis();
        const String path = String((int)f), si = data_field_unit(f), label = data_field_label(f);
        String unit, text = "--";
        const float v = get_sensor_value_by_path(path);
        if (!isnan(v)) {
            const float shown = convert_unit(v, si, path, unit);
            const int kind = data_field_angle_kind(path, si);
            if (kind == DATA_ANGLE_BEARING || kind == DATA_ANGLE_PLAIN) unit = "\xC2\xB0";
            text = String(shown, (unsigned)(f == N2K_LATITUDE || f == N2K_LONGITUDE ? 5 : get_display_decimals(label.c_str())));
            if (unit.length()) text += (unit == "\xC2\xB0" ? "" : " ") + unit;
        }
        const bool other = l.other_ms != 0 && now - l.other_ms < 60000;
        if (j.length() > 1) j += ",";
        j += "[\"" + json_escape(label) + "\",\"" + json_escape(text) + "\"," + l.src + "," + l.inst + "," +
             (uint32_t)((now - l.ms) / 1000) + "," + (other ? (int)l.other_src : -1) + "," + (int)l.other_inst + "]";
    }
    j += "]";
    config_server.sendHeader("Cache-Control", "no-store");
    config_server.send(200, "application/json", j);
}

static void handle_sources_page() {
    String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
    html += STYLE;
    html += "<title>Data Sources</title></head><body><div class='container'>"
            "<h2>Data Sources</h2>"
            "<p style='font-size:0.9em'>Where each NMEA 2000 value comes from. A value follows one device, "
            "so two GPSs or two depth sounders don't take turns on it:</p>"
            "<ul style='font-size:0.9em;text-align:left'>"
            "<li>The lowest instance (tank 0 before tank 1). Instance 1 of an engine, tank or battery also has its own &ldquo;2&rdquo; field.</li>"
            "<li>Of devices with the same instance, the first one heard. If it sends nothing for 10 seconds, the next takes over.</li></ul>"
            "<div style='overflow-x:auto'><table style='width:100%;border-collapse:collapse;font-size:0.9em'>"
            "<thead><tr style='text-align:left;border-bottom:1px solid #999'>"
            "<th>Data</th><th>Value</th><th>Device address</th><th>Instance</th><th>Last heard</th><th>Also sent by</th></tr></thead>"
            "<tbody id='rows'><tr><td colspan='6'>Loading&hellip;</td></tr></tbody></table></div>"
            "<p style='margin-top:20px'><a href='/'>&#8592; Back</a></p>"
            "<script>"
            "function cell(r,t,c){var d=r.insertCell();d.textContent=t;d.style.padding='3px 4px';if(c)d.style.color=c;}"
            "function load(){fetch('/n2k-sources').then(function(r){return r.json();}).then(function(d){"
            "var b=document.getElementById('rows');b.textContent='';"
            "if(!d.length){cell(b.insertRow(),'No NMEA 2000 data received yet.');b.rows[0].cells[0].colSpan=6;return;}"
            "d.sort(function(a,b){return a[0].localeCompare(b[0],undefined,{numeric:true});});"
            "d.forEach(function(e){var r=b.insertRow(),old=e[4]>10;r.style.borderBottom='1px solid #ddd';"
            "cell(r,e[0]);cell(r,e[1]);cell(r,e[2]);cell(r,e[3]);"
            "cell(r,e[4]<3?'now':e[4]<120?e[4]+' s ago':Math.round(e[4]/60)+' min ago',old?'#b26a00':'');"
            "cell(r,e[5]<0?'':'device '+e[5]+', instance '+e[6]);});"
            "}).catch(function(){});}"
            "load();setInterval(load,2000);"
            "</script></div></body></html>";
    config_server.send(200, "text/html", html);
}

void handle_root() {
    int cs = ui_get_current_screen();
    String html = "<html><head>";
    html += STYLE;
    html += "<title>ESP32 Gauge Config</title></head><body><div class='container'>";
    html += "<div class='tab-content' style='text-align:center;'>";
    html += "<h1>ESP32 Gauge Config</h1>";
    html += "<div class='status'>Status: " + String(WiFi.isConnected() ? "Connected" : "AP Mode") + "<br>IP: " + WiFi.localIP().toString();
    if (saved_hostname.length()) {
        html += "<br>Hostname: " + (saved_hostname + ".local") + "</div>";
    } else {
        html += "<br>Hostname: (not set)</div>";
    }
    // Screens selector in a colored container
    html += "<div class='screens-container'>";
    html += "<div class='screens-title'>Screens</div>";
    html += "<div class='screens-row'>";
    for (int i = 1; i <= NUM_SCREENS; ++i) {
        String redirect = "/set-screen?screen=" + String(i);
        if (i == cs) {
            html += "<button class='tab-btn' style='background:#d0e9ff;font-weight:700' onclick=\"location.href='" + redirect + "'\">Screen " + String(i) + "</button>";
        } else {
            html += "<button class='tab-btn' onclick=\"location.href='" + redirect + "'\">Screen " + String(i) + "</button>";
        }
    }
    html += "</div></div>";

    html += "<div class='root-actions' style='margin-top:12px;'>";
    html += "<button class='tab-btn' onclick=\"location.href='/data'\">Data Setup</button>";
    html += "<button class='tab-btn' onclick=\"location.href='/sources'\">Data Sources</button>";
    html += "<button class='tab-btn' onclick=\"location.href='/network'\">Network Setup</button>";
    html += "<button class='tab-btn' onclick=\"location.href='/gauges'\">Gauge Setup</button>";
    html += "<button class='tab-btn' onclick=\"location.href='/needles'\">Needles</button>";
    html += "<button class='tab-btn' onclick=\"location.href='/assets'\">Assets</button>";
    html += "<button class='tab-btn' onclick=\"location.href='/device'\">Device Setup</button>";
    html += "<button class='tab-btn' onclick=\"location.href='/backup'\">Backup</button>";
    html += "<button class='tab-btn' onclick=\"location.href='/update'\">Firmware Update</button>";
    html += "</div>"; // root-actions
    html += "<div style='text-align:center;margin-top:18px;font-size:0.8em;color:#888;'>Firmware: " + String(FW_VERSION) + "</div>";
    html += "</div>"; // tab-content
    html += "</div></body></html>";
    config_server.send(200, "text/html", html);
}

// ── Background WiFi scan cache ───────────────────────────────────────────────
// The scan runs asynchronously from poll_wifi_scan() called in loop().
// handle_scan_wifi() returns the cached result instantly so the HTTP
// connection is never held open during the radio sweep (which drops AP clients).
static String   g_wifi_scan_cache    = "[]";  // last completed scan JSON
static bool     g_wifi_scan_running  = false;
static uint32_t g_wifi_scan_started  = 0;

// Called from loop() — starts and collects async scans outside any HTTP handler.
void poll_wifi_scan() {
    if (!g_wifi_scan_running) return;
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) {
        // Still running — time out after 8 s to avoid a stuck state
        if (millis() - g_wifi_scan_started > 8000) {
            WiFi.scanDelete();
            g_wifi_scan_running = false;
        }
        return;
    }
    // Scan finished (n >= 0) or failed (n == WIFI_SCAN_FAILED)
    if (n < 0) n = 0;
    String json = "[";
    for (int i = 0; i < n; i++) {
        if (i > 0) json += ",";
        String ssid = WiFi.SSID(i);
        ssid.replace("\"", "\\\"");
        json += "{\"ssid\":\"" + ssid + "\",\"rssi\":" + String(WiFi.RSSI(i))
              + ",\"enc\":" + String(WiFi.encryptionType(i) != WIFI_AUTH_OPEN ? 1 : 0) + "}";
    }
    json += "]";
    WiFi.scanDelete();
    g_wifi_scan_cache   = json;
    g_wifi_scan_running = false;
}

void handle_scan_wifi() {
    // Kick off a new background scan (no-op if one is already running).
    if (!g_wifi_scan_running) {
        WiFi.scanNetworks(/*async=*/true);
        g_wifi_scan_running = true;
        g_wifi_scan_started = millis();
        // Return "scanning" so the browser retries — do NOT block here.
        config_server.send(202, "application/json", "{\"scanning\":true}");
        return;
    }
    // A scan is in progress — tell the browser to retry in a moment.
    config_server.send(202, "application/json", "{\"scanning\":true}");
}

void handle_scan_wifi_results() {
    // Returns the cached results (or empty array if no scan done yet).
    config_server.send(200, "application/json", g_wifi_scan_cache);
}

static String rssi_bar(int rssi) {
    // Returns a simple text/HTML indicator for signal strength
    int pct = constrain(2 * (rssi + 100), 0, 100);
    String color = (pct > 60) ? "#2a2" : (pct > 30) ? "#da2" : "#d22";
    return String(rssi) + " dBm (" + String(pct) + "%) "
         + "<span style='display:inline-block;width:80px;background:#eee;border-radius:3px;height:12px;vertical-align:middle'>"
         + "<span style='display:inline-block;width:" + String(pct) + "%;background:" + color + ";height:100%;border-radius:3px'></span></span>";
}

static String html_attr_escape(const String& in) {
    String out;
    for (size_t i = 0; i < in.length(); i++) {
        char c = in[i];
        if (c == '&') out += "&amp;";
        else if (c == '\'') out += "&#39;";
        else if (c == '"') out += "&quot;";
        else if (c == '<') out += "&lt;";
        else if (c == '>') out += "&gt;";
        else out += c;
    }
    return out;
}

static String json_escape(const String& in) {
    String out;
    for (size_t i = 0; i < in.length(); i++) {
        char c = in[i];
        if (c == '"' || c == '\\') { out += '\\'; out += c; }
        else if ((uint8_t)c < 0x20) out += ' ';
        else out += c;
    }
    return out;
}


void handle_network_page() {
    String html = "<html><head>";
    html += STYLE;
    html += "<title>Network Setup</title></head><body><div class='container'>";
    html += "<div class='tab-content'>";
    html += "<h2>Network Setup</h2>";

    // WiFi status / signal strength panel
    if (WiFi.isConnected()) {
        html += "<div style='background:#e8f5e9;border:1px solid #a5d6a7;border-radius:6px;padding:10px;margin-bottom:14px;text-align:center'>";
        html += "<b>Connected to:</b> " + WiFi.SSID() + "<br>";
        html += "<b>IP:</b> " + WiFi.localIP().toString() + "<br>";
        html += "<b>Signal:</b> " + rssi_bar(WiFi.RSSI());
        html += "</div>";
    } else {
        html += "<div style='background:#fff3e0;border:1px solid #ffcc80;border-radius:6px;padding:10px;margin-bottom:14px;text-align:center'>";
        html += "<b>WiFi:</b> Not connected (AP Mode)<br>";
        html += "<b>AP IP:</b> " + WiFi.softAPIP().toString();
        html += "</div>";
    }

    html += "<form method='POST' action='/save-wifi'>";
    // SSID row with scan button
    html += "<div class='form-row'><label>SSID:</label>"
            "<input id='ssid' name='ssid' type='text' value='" + saved_ssid + "' style='width:40%'>"
            " <button type='button' id='scanBtn' onclick='scanWifi()' style='padding:6px 12px;cursor:pointer'>Scan</button>"
            "</div>";
    html += "<div id='scanResults' style='margin:0 0 10px 148px;display:none'></div>";
    html += "<div class='form-row'><label>Password:</label><input name='password' type='password' value='" + saved_password + "'></div>";

    html += "<div class='form-row'><label>ESP32 Hostname:</label><input name='hostname' type='text' value='" + saved_hostname + "'></div>";

    html += "<div class='form-row'><label>WiFi wait (s):</label><input name='wifi_wait' type='number' min='15' max='300' step='1' value='" + String(wifi_wait_sec) + "'></div>";

    html += "<div class='form-row'><label></label><small style='color:#666'>How long to look for your WiFi at start-up before switching to the setup hotspot. Default 15. Increase it (e.g. 90) if your router takes longer to start than the display. While it's looking, the screen doesn't update or respond to touch, so a longer wait means a longer frozen screen when the WiFi isn't there (or the password is wrong).</small></div>";

    html += "<div style='text-align:center;margin-top:16px;'><button class='tab-btn' type='submit' style='padding:10px 18px;'>Save & Reboot</button></div>";
    html += "</form>";

    html += "<p style='text-align:center; margin-top:10px;'><a href='/'>Back</a></p>";

    // JavaScript for WiFi scanning — two-phase: kick /scan-wifi then poll /scan-wifi-results
    html += "<script>"
            "function renderNets(nets){"
              "var btn=document.getElementById('scanBtn');"
              "var div=document.getElementById('scanResults');"
              "if(!nets.length){div.innerHTML='No networks found.';btn.disabled=false;btn.textContent='Scan';return;}"
              "nets.sort(function(a,b){return b.rssi-a.rssi;});"
              "var seen={};"
              "var t='<table style=\"width:100%;border-collapse:collapse;font-size:0.9em\">';"
              "t+='<tr style=\"background:#e3edf7\"><th style=\"padding:4px 6px;text-align:left\">SSID</th><th>Signal</th><th>Sec</th><th></th></tr>';"
              "nets.forEach(function(n){"
                "if(seen[n.ssid])return;seen[n.ssid]=1;"
                "var pct=Math.min(100,Math.max(0,2*(n.rssi+100)));"
                "var col=pct>60?'#2a2':pct>30?'#da2':'#d22';"
                "var bar='<span style=\"display:inline-block;width:60px;background:#eee;border-radius:3px;height:10px\">"
                  "<span style=\"display:inline-block;width:'+pct+'%;background:'+col+';height:100%;border-radius:3px\"></span></span> '+n.rssi+'dBm';"
                "t+='<tr style=\"border-bottom:1px solid #ddd\"><td style=\"padding:4px 6px\">'+n.ssid+'</td><td style=\"text-align:center\">'+bar+'</td>"
                  "<td style=\"text-align:center\">'+(n.enc?'&#128274;':'Open')+'</td>"
                  "<td><button type=\"button\" style=\"padding:2px 8px;cursor:pointer\" onclick=\"pickSsid(\\''+n.ssid.replace(/'/g,\"\\\\'\")+'\\')\">&rarr;</button></td></tr>';"
              "});"
              "t+='</table>';div.innerHTML=t;"
              "btn.disabled=false;btn.textContent='Scan';"
            "}"
            "function pollResults(attempts){"
              "if(attempts<=0){document.getElementById('scanResults').innerHTML='Scan timed out.';document.getElementById('scanBtn').disabled=false;document.getElementById('scanBtn').textContent='Scan';return;}"
              "setTimeout(function(){"
                "fetch('/scan-wifi-results').then(function(r){return r.json();}).then(function(nets){"
                  "renderNets(nets);"
                "}).catch(function(){pollResults(attempts-1);});"
              "},1500);"
            "}"
            "function scanWifi(){"
              "var btn=document.getElementById('scanBtn');"
              "var div=document.getElementById('scanResults');"
              "btn.disabled=true;btn.textContent='Scanning...';"
              "div.style.display='block';div.innerHTML='Scanning (takes ~4s)...';"
              // Kick off the scan — returns 202 immediately, radio sweeps in background
              "fetch('/scan-wifi').then(function(){pollResults(8);}).catch(function(e){div.innerHTML='Scan error: '+e;btn.disabled=false;btn.textContent='Scan';});"
            "}"
            "function pickSsid(s){document.getElementById('ssid').value=s;}"
            "</script>";

    html += "</div></div></body></html>";
    config_server.send(200, "text/html", html);
}


// Reads the NMEA 2000 data source fields posted with the Network form.
// Returns false (with a message) if the WiFi gateway settings are incomplete.
static bool read_n2k_source_args(N2kGwSettings& gw, String& problem) {
    String src = config_server.arg("src");
    gw.off = src == "off";
    gw.demo = src == "demo";
    gw.use_wifi = src == "wifi";
    gw.format = (uint8_t)constrain(config_server.arg("fmt").toInt(), N2KGW_FMT_YDRAW, N2KGW_FMT_SEASMART);
    gw.udp = config_server.arg("proto") == "udp";
    gw.host = config_server.arg("host");
    gw.host.trim();
    long port = config_server.arg("port").toInt();
    gw.port = (port >= 1 && port <= 65535) ? (uint16_t)port : 0;

    if (gw.use_wifi && gw.port == 0) problem = "Please enter the gateway's port (1-65535).";
    else if (gw.use_wifi && !gw.udp && gw.host.length() == 0) problem = "Please enter the gateway's IP address.";
    return problem.length() == 0;
}

// ── Data Setup page: NMEA 2000 and NMEA 0183 sources ───────────────────────
void handle_data_page() {
    auto sel = [](bool on) { return on ? String(" selected") : String(""); };
    String html = "<html><head>";
    html += STYLE;
    html += "<title>Data Setup</title>"
            "<style>"
            "#traffic{background:#0d1117;color:#c9d1d9;font:12px/1.35 Consolas,Menlo,monospace;height:220px;overflow-y:auto;"
              "margin:6px 0 0;padding:6px 8px;border-radius:6px;white-space:pre;"
              // Or the browser scrolls the whole page when old lines are removed
              "overflow-anchor:none}"
            "#traffic .b{color:#ff7b72}#traffic .j{color:#8b949e}#traffic .i{color:#79c0ff}"
            ".traffic-bar{display:flex;justify-content:space-between;align-items:center;font-size:0.85em;color:#666;margin-top:10px}"
            ".traffic-bar button{padding:3px 10px;cursor:pointer;margin-left:4px}"
            "</style></head><body><div class='container'>";
    html += "<div class='tab-content'>";
    html += "<h2>Data Setup</h2>";

    // ── NMEA 2000: CAN port or WiFi gateway. Chosen at start-up, so saving reboots.
    {
        const N2kGwSettings& gw = n2k_gw_settings();
        html += "<h3 style='margin-top:12px;'>NMEA 2000</h3>";
        html += "<form method='POST' action='/save-n2k'>";
        html += "<div class='form-row'><label>Status:</label><span id='n2kstat' style='color:#888'>checking...</span></div>";
        html += "<div class='form-row'><label>Source:</label><select name='src' id='n2ksrc' onchange='n2kSrcChanged()'>"
                "<option value='off'" + sel(gw.off) + ">Off</option>"
                "<option value='can'" + sel(!gw.off && !gw.use_wifi && !gw.demo) + ">CAN port (wired to the NMEA 2000 bus)</option>"
                "<option value='wifi'" + sel(!gw.off && gw.use_wifi && !gw.demo) + ">WiFi gateway</option>"
                "<option value='demo'" + sel(!gw.off && gw.demo) + ">Demonstration (synthetic data)</option></select></div>";
        html += "<div id='n2koff' style='display:" + String(gw.off ? "block" : "none") + "'>"
                "<p style='color:#888;font-size:0.85em;margin:4px 0 0'>No NMEA 2000 data: the CAN port isn't opened and no gateway is used. "
                "Fields from NMEA 2000 show -- ; NMEA 0183, I2C and Signal K data still work.</p></div>";
        html += "<div id='n2kdemo' style='display:" + String(!gw.off && gw.demo ? "block" : "none") + "'>"
                "<p style='color:#888;font-size:0.85em;margin:4px 0 0'>Synthetic data from a twin-engine motor boat cruising in slow loops, "
                "with realistic values for every NMEA 2000 PGN the display reads: engines, tanks, batteries, navigation, wind, "
                "depth, temperatures and a few AIS targets.</p></div>";
        html += "<div id='n2kgw' style='display:" + String(!gw.off && gw.use_wifi && !gw.demo ? "block" : "none") + "'>";
        html += "<div class='form-row'><label>Gateway format:</label><select name='fmt'>";
        for (uint8_t f = N2KGW_FMT_YDRAW; f <= N2KGW_FMT_SEASMART; f++) {
            html += "<option value='" + String(f) + "'" + sel(gw.format == f) + ">" + n2k_gw_format_name(f) + "</option>";
        }
        html += "</select></div>";
        html += "<div class='form-row'><label>Connection:</label><select name='proto' id='n2kproto' onchange='n2kSrcChanged()'>"
                "<option value='tcp'" + sel(!gw.udp) + ">TCP (display connects to the gateway)</option>"
                "<option value='udp'" + sel(gw.udp) + ">UDP (gateway sends to the display)</option></select></div>";
        html += "<div class='form-row' id='n2khostrow'><label>Gateway IP address:</label><input name='host' type='text' value='" + html_attr_escape(gw.host) + "' placeholder='e.g. 192.168.4.1'></div>";
        html += "<div class='form-row'><label>Port:</label><input name='port' type='number' min='1' max='65535' value='" + (gw.port ? String(gw.port) : String("")) + "'></div>";
        html += "<p style='color:#888;font-size:0.85em;margin:4px 0 0'>Use the data format, port and protocol set up on your gateway's own settings page. "
                "The display only receives data and never sends anything to the gateway or the NMEA 2000 bus. "
                "The display must be on the same WiFi network as the gateway: either your boat's router, or the gateway's own WiFi hotspot "
                "if it has one. Set the WiFi on the <a href='/network'>Network Setup</a> page.</p>";
        html += "</div>";
        html += "<div style='text-align:center;margin-top:12px;'><button class='tab-btn' type='submit' style='padding:10px 18px;'>Save &amp; Reboot</button></div>";
        html += "</form>";
    }

    // ── NMEA 0183: serial port. Applied straight away, no reboot.
    {
        const Nmea0183Settings& ns = nmea0183_settings();
        static const uint32_t bauds[] = {4800, 9600, 19200, 38400, 57600, 115200};
        html += "<h3 style='margin-top:26px;border-top:1px solid #e6e9f2;padding-top:16px;'>NMEA 0183</h3>";
        html += "<form id='f0183' onsubmit='return save0183()'>";
        html += "<div class='form-row'><label>Status:</label><span id='st0183' style='color:#888'>checking...</span></div>";
        html += "<div class='form-row'><label>Serial port:</label><select name='port' id='port0183' onchange='port0183Changed()'>"
                "<option value='0'" + sel(ns.port == NMEA0183_PORT_OFF) + ">Off</option>"
                "<option value='1'" + sel(ns.port == NMEA0183_PORT_RS485) + ">RS485 terminal (A/B)</option>"
                "<option value='2'" + sel(ns.port == NMEA0183_PORT_DEMO) + ">Demonstration (synthetic data)</option></select></div>";
        html += "<div id='demo0183' style='display:none'><p style='color:#888;font-size:0.85em;margin:4px 0 0'>"
                "Synthetic GPS, heading, depth, wind, speed and water temperature sentences for demonstration and testing</p></div>";
        html += "<div id='hw0183'>";
        html += "<div class='form-row'><label>Baud rate:</label><select name='baud'>";
        for (uint32_t b : bauds) {
            String label = String(b);
            if (b == 4800)  label += " (standard)";
            if (b == 38400) label += " (high speed, AIS)";
            html += "<option value='" + String(b) + "'" + sel(ns.baud == b) + ">" + label + "</option>";
        }
        html += "</select></div>";
        html += "<div class='form-row'><label>Reconnect automatically:</label><input name='reconnect' type='checkbox' value='1'"
                + String(ns.auto_reconnect ? " checked" : "") + "></div>";
        html += "<div class='form-row'><label></label><small style='color:#666'>If no data arrives for 10 s (the instrument restarted or a cable "
                "came loose), the display reopens the port, then tries again after 5, 10, 20 and 40 s, and every 60 s after that until data comes back.</small></div>";
        html += "<p style='color:#888;font-size:0.85em;margin:4px 0 0'>Wire the instrument's NMEA 0183 output to the RS485 terminal: "
                "its &ldquo;+&rdquo; (or A, TX+) to A and its &ldquo;&minus;&rdquo; (or B, TX&minus;) to B. "
                "If the traffic below shows garbled characters, check the baud rate or swap the A and B wires. "
                "The display only listens; it never sends on this port.</p>";
        html += "</div>";   // hw0183
        html += "<div style='text-align:center;margin-top:12px;'><button class='tab-btn' id='btn0183' type='submit' style='padding:10px 18px;'>Save &amp; Connect</button></div>";
        html += "</form>";

        html += "<div class='traffic-bar'><span id='cnt0183'></span><span>"
                "<button type='button' id='pause0183' onclick='togglePause()'>Pause</button>"
                "<button type='button' onclick='clearTraffic()'>Clear</button></span></div>";
        html += "<pre id='traffic'></pre>";
    }

    // ── I2C motion sensor (imu_i2c.cpp). Applied straight away, no reboot.
    imu_settings_html(html);

    html += "<p style='text-align:center; margin-top:14px;'><a href='/'>Back</a></p>";

    html += "<script>"
            // NMEA 2000 status, every 2 s
            "function pollN2k(){"
              "fetch('/n2k-stats').then(function(r){return r.json();}).then(function(d){"
                "var el=document.getElementById('n2kstat');"
                "if(d.src==='off'){"
                  "el.style.color='#888';el.style.fontWeight='normal';el.textContent='Off';"
                "}else if(d.src==='demo'){"
                  "var ok=d.demo.indexOf('not running')<0;"
                  "el.style.color=ok?'#4a4':'#c80';el.style.fontWeight=ok?'bold':'normal';"
                  "el.textContent=d.demo;"
                "}else if(d.pgns>0){"
                  "el.style.color='#4a4';el.style.fontWeight='bold';"
                  "el.textContent='Active' + (d.src==='wifi'?' via WiFi gateway':'') + ' (' + d.pgns + ' PGNs received)';"
                "}else{"
                  "el.style.color='#c80';el.style.fontWeight='normal';"
                  "el.textContent=d.src==='wifi'?'No data yet':'No data (bus connected?)';"
                "}"
                "if(d.src==='wifi'){"
                  "el.textContent+=' - ' + d.gw + (d.bad>0?' (' + d.bad + ' unreadable lines: check the format)':'');"
                "}"
              "}).catch(function(){});"
              "setTimeout(pollN2k,2000);"
            "}"
            "pollN2k();"
            "function n2kSrcChanged(){"
              "var v=document.getElementById('n2ksrc').value;"
              "document.getElementById('n2kgw').style.display=v==='wifi'?'block':'none';"
              "document.getElementById('n2kdemo').style.display=v==='demo'?'block':'none';"
              "document.getElementById('n2koff').style.display=v==='off'?'block':'none';"
              "document.getElementById('n2khostrow').style.display=document.getElementById('n2kproto').value==='tcp'?'':'none';"
            "}"
            "n2kSrcChanged();"
            // NMEA 0183 status + traffic, every 1 s
            "var seq0183=0,paused=false,MAXL=300;"
            "var tr=document.getElementById('traffic');"
            "function esc(s){return s.replace(/&/g,'&amp;').replace(/</g,'&lt;');}"
            "function addLines(l){"
              "if(!l.length)return;"
              "var atEnd=tr.scrollTop+tr.clientHeight>=tr.scrollHeight-4;"
              "var h='';"
              "l.forEach(function(e){"
                "var c=e[0]==2?'b':e[0]==3?'j':e[0]==4?'i':'';"
                "var t=e[0]==4?'-- '+e[1]+' --':e[0]==2?e[1]+'   (bad checksum)':e[1];"
                "h+='<div'+(c?' class=\"'+c+'\"':'')+'>'+esc(t)+'</div>';"
              "});"
              "tr.insertAdjacentHTML('beforeend',h);"
              "var y=tr.scrollTop,full=tr.scrollHeight;"
              "while(tr.childNodes.length>MAXL)tr.removeChild(tr.firstChild);"
              // Follow the newest line, or if scrolled up stay on the same lines
              "tr.scrollTop=atEnd?tr.scrollHeight:y-(full-tr.scrollHeight);"
            "}"
            "function poll0183(){"
              "fetch('/nmea0183/log?since='+seq0183).then(function(r){return r.json();}).then(function(d){"
                "var el=document.getElementById('st0183');"
                "el.textContent=d.st;"
                "var good=d.st.indexOf('Receiving on')===0||d.st.indexOf('Demonstration data:')===0;"
                "el.style.color=good?'#4a4':d.st==='Off'?'#888':'#c80';"
                "el.style.fontWeight=good?'bold':'normal';"
                "document.getElementById('cnt0183').textContent=d.st==='Off'?'':"
                  "d.n+' sentences, '+d.bad+' bad checksums, '+d.junk+' unreadable lines, '+d.bytes+' bytes';"
                "if(d.seq<seq0183)seq0183=0;"
                "if(!paused){addLines(d.l);seq0183=d.seq;}"
              "}).catch(function(){});"
              "setTimeout(poll0183,1000);"
            "}"
            "poll0183();"
            "function port0183Changed(){"
              "var v=document.getElementById('port0183').value;"
              "document.getElementById('hw0183').style.display=v==='1'?'block':'none';"
              "document.getElementById('demo0183').style.display=v==='2'?'block':'none';"
            "}"
            "port0183Changed();"
            "function togglePause(){paused=!paused;document.getElementById('pause0183').textContent=paused?'Resume':'Pause';}"
            "function clearTraffic(){tr.innerHTML='';}"
            "function save0183(){"
              "var b=document.getElementById('btn0183');b.disabled=true;b.textContent='Connecting...';"
              "fetch('/save-0183',{method:'POST',body:new URLSearchParams(new FormData(document.getElementById('f0183')))})"
                ".then(function(r){return r.json();}).then(function(d){"
                  "b.textContent=d.ok?'Saved':'Not saved';"
                "}).catch(function(){b.textContent='Not saved';})"
                ".finally(function(){setTimeout(function(){b.disabled=false;b.textContent='Save & Connect';},1500);});"
              "return false;"
            "}"
            "</script>";

    html += "</div></div></body></html>";
    config_server.send(200, "text/html", html);
}

// NMEA 2000 source is picked at start-up (CAN vs WiFi), so saving reboots.
void handle_save_n2k() {
    if (config_server.method() != HTTP_POST) {
        config_server.send(405, "text/plain", "Method Not Allowed");
        return;
    }
    N2kGwSettings gw;
    String problem;
    if (!read_n2k_source_args(gw, problem)) {
        String html = "<html><head>";
        html += STYLE;
        html += "<title>Not saved</title></head><body><div class='container'>";
        html += "<h2>Not saved</h2><p>" + problem + "</p><p><a href='/data'>Back</a></p></div></body></html>";
        config_server.send(400, "text/html", html);
        return;
    }
    n2k_gw_save(gw);
    Serial.printf("[N2K] Saved: source=%s fmt=%u %s %s:%u\n", gw.off ? "off" : gw.demo ? "demo" : gw.use_wifi ? "wifi" : "can",
                  gw.format, gw.udp ? "UDP" : "TCP", gw.host.c_str(), gw.port);
    String html = "<html><head>";
    html += STYLE;
    html += "<title>Saved</title></head><body><div class='container'>";
    html += "<h2>Settings saved.<br>Rebooting...</h2>";
    html += "</div></body></html>";
    config_server.send(200, "text/html", html);
    delay(1000);
    ESP.restart();
}

// NMEA 0183 applies straight away; the page posts this with fetch() so the
// traffic window keeps running.
void handle_save_0183() {
    if (config_server.method() != HTTP_POST) {
        config_server.send(405, "text/plain", "Method Not Allowed");
        return;
    }
    Nmea0183Settings s;
    long port = config_server.arg("port").toInt();
    s.port = (port == NMEA0183_PORT_RS485 || port == NMEA0183_PORT_DEMO) ? (uint8_t)port : (uint8_t)NMEA0183_PORT_OFF;
    s.auto_reconnect = config_server.hasArg("reconnect");
    uint32_t baud = (uint32_t)config_server.arg("baud").toInt();
    s.baud = nmea0183_valid_baud(baud) ? baud : 4800;
    nmea0183_apply(s);
    config_server.send(200, "application/json", "{\"ok\":true}");
}

void handle_save_wifi() {
    if (config_server.method() == HTTP_POST) {
        saved_ssid = config_server.arg("ssid");
        saved_password = config_server.arg("password");
        // Signal K isn't on the Network page: only change it if a form sends it,
        // otherwise every WiFi save would blank the saved server.
        if (config_server.hasArg("signalk_ip"))   saved_signalk_ip = config_server.arg("signalk_ip");
        if (config_server.hasArg("signalk_port")) saved_signalk_port = config_server.arg("signalk_port").toInt();
        saved_hostname = config_server.arg("hostname");
        if (config_server.hasArg("wifi_wait")) {
            long w = config_server.arg("wifi_wait").toInt();
            if (w < WIFI_WAIT_MIN) w = WIFI_WAIT_MIN;
            if (w > WIFI_WAIT_MAX) w = WIFI_WAIT_MAX;
            wifi_wait_sec = (uint16_t)w;
        }
        save_preferences();
        Serial.println("[WiFi Config] SSID: " + saved_ssid);
        Serial.println("[WiFi Config] SignalK IP: " + saved_signalk_ip);
        Serial.printf("[WiFi Config] SignalK Port: %u\n", saved_signalk_port);
        Serial.println("[WiFi Config] Hostname: " + saved_hostname);
        String html = "<html><head>";
        html += STYLE;
        html += "<title>Saved</title></head><body><div class='container'>";
        html += "<h2>Settings saved.<br>Rebooting...</h2>";
        html += "</div></body></html>";
        config_server.send(200, "text/html", html);
        delay(1000);
        ESP.restart();
    } else {
        config_server.send(405, "text/plain", "Method Not Allowed");
    }
}

bool Touch_Present(void);  // Touch_GT911.cpp

void handle_device_page() {
    String html = "<html><head>";
    html += STYLE;
    html += "<title>Device Setup</title></head><body><div class='container'>";
    html += "<div class='tab-content'>";
    html += "<h2>Device Setup</h2>";
    html += "<form method='POST' action='/save-device'>";
    // Auto-scroll (dropdown matching screen options)
    if (!Touch_Present()) {
        html += "<p style='background:#fff3e0;border:1px solid #ffcc80;border-radius:6px;padding:8px 10px'>"
                "<b>No touch screen detected.</b> Use Auto-scroll to move between screens, and set brightness on this page.</p>";
    }
    html += "<div class='form-row'><label>Auto-scroll:</label><select name='auto_scroll'>";
    html += "<option value='0'" + String(auto_scroll_sec==0?" selected":"") + ">Off</option>";
    html += "<option value='5'" + String(auto_scroll_sec==5?" selected":"") + ">5s</option>";
    html += "<option value='10'" + String(auto_scroll_sec==10?" selected":"") + ">10s</option>";
    html += "<option value='30'" + String(auto_scroll_sec==30?" selected":"") + ">30s</option>";
    html += "<option value='60'" + String(auto_scroll_sec==60?" selected":"") + ">60s</option>";
    html += "</select></div>";
    // Screen off timeout
    html += "<div class='form-row'><label>Screen Sleep:</label><select name='screen_off_timeout'>";
    html += "<option value='0'"  + String(screen_off_timeout_min==0 ?" selected":"") + ">Always on</option>";
    html += "<option value='1'"  + String(screen_off_timeout_min==1 ?" selected":"") + ">1 min</option>";
    html += "<option value='5'"  + String(screen_off_timeout_min==5 ?" selected":"") + ">5 min</option>";
    html += "<option value='10'" + String(screen_off_timeout_min==10?" selected":"") + ">10 min</option>";
    html += "<option value='30'" + String(screen_off_timeout_min==30?" selected":"") + ">30 min</option>";
    html += "</select></div>";
    // When a field that has stopped arriving counts as no data
    {
        static const struct { uint16_t sec; const char* name; } T[] = {
            {10, "10 s"}, {30, "30 s"}, {60, "1 min"}, {120, "2 min"}, {300, "5 min"}, {600, "10 min"}, {0, "Never"}};
        bool listed = false;
        html += "<div class='form-row'><label>No data after:</label><select name='data_timeout' "
                "title='A field that stops arriving: its needle hides and its value shows --'>";
        for (const auto& t : T) {
            if (t.sec == data_timeout_sec) listed = true;
            html += "<option value='" + String(t.sec) + "'" + (t.sec == data_timeout_sec ? " selected" : "") + ">" + t.name + "</option>";
        }
        if (!listed)                                  // from a loaded configuration file
            html += "<option value='" + String(data_timeout_sec) + "' selected>" + String(data_timeout_sec) + " s</option>";
        html += "</select></div><p style='font-size:0.85em;color:#555;margin:2px 0 10px'>When a field stops arriving for this long, "
                "its gauge needle hides and its value shows <b>--</b>. Headings, angles, wind and dials do so after 5 seconds.</p>";
    }
    // Rotate 180° (for a display mounted upside down)
    html += "<div class='form-row'><label>Rotate 180&deg;:</label><input name='rotate_180' type='checkbox' value='1'"
            + String(display_rotate_180 ? " checked" : "") + "></div>";
    // Brightness — V4: unified slider (10-200, with red mode below 110), V3: 4-step slider
    if (is_board_v4()) {
        html += "<div class='form-row'><label>Brightness:</label>";
        html += "<input type='range' name='brightness_lv' min='10' max='200' value='" + String(brightness_level) + "'";
        html += " oninput='var v=parseInt(this.value),s=this.nextElementSibling;";
        html += "if(v>=110){var f=(v-110)/90;var p=Math.round(20+f*f*80);s.textContent=p+\"%\";s.style.color=\"#111\";}";
        html += "else{var f=(v-10)/99;var p=Math.round(20+f*f*80);s.textContent=\"R:\"+p+\"%\";s.style.color=\"#f44\";}' style='width:120px;vertical-align:middle;'>";
        {
            float frac;
            int pwm;
            if (brightness_level >= 110) {
                frac = (float)(brightness_level - 110) / 90.0f;
            } else {
                frac = (float)(brightness_level - 10) / 99.0f;
            }
            pwm = 20 + (int)(frac * frac * 80.0f);
            if (brightness_level >= 110) {
                html += "<span style='margin-left:8px;color:#111;'>" + String(pwm) + "%</span>";
            } else {
                html += "<span style='margin-left:8px;color:#f44;'>R:" + String(pwm) + "%</span>";
            }
        }
        html += "</div>";
    } else {
        static const char *blabels[] = {"Normal", "Dim", "Night", "Night+"};
        html += "<div class='form-row'><label>Brightness:</label>";
        html += "<input type='range' name='brightness_lv' min='0' max='3' value='" + String(brightness_level) + "'";
        html += " oninput='this.nextElementSibling.textContent=[\"Normal\",\"Dim\",\"Night\",\"Night+\"][this.value]'";
        html += " style='width:120px;vertical-align:middle;'>";
        html += "<span style='margin-left:8px;color:#fff;'>" + String(blabels[brightness_level < 4 ? brightness_level : 0]) + "</span>";
        html += "</div>";
    }
    // Unit system
    html += "<div class='form-row'><label>Units:</label><select name='unit_system'>";
    html += "<option value='0'" + String(unit_system==UNIT_METRIC?" selected":"") + ">Metric</option>";
    html += "<option value='1'" + String(unit_system==UNIT_IMPERIAL_US?" selected":"") + ">Imperial US</option>";
    html += "<option value='2'" + String(unit_system==UNIT_IMPERIAL_UK?" selected":"") + ">Imperial UK</option>";
    html += "<option value='3'" + String(unit_system==UNIT_NAUTICAL_METRIC?" selected":"") + ">Nautical Metric</option>";
    html += "<option value='4'" + String(unit_system==UNIT_NAUTICAL_IMP_US?" selected":"") + ">Nautical Imperial US</option>";
    html += "<option value='5'" + String(unit_system==UNIT_NAUTICAL_IMP_UK?" selected":"") + ">Nautical Imperial UK</option>";
    html += "</select></div>";
    // Own MMSI for AIS self-filtering
    html += "<div class='form-row'><label>Own MMSI:</label><input name='own_mmsi' type='text' maxlength='9' placeholder='e.g. 123456789' value='" + saved_own_mmsi + "'></div>";
    html += "<div id='unit-summary' style='margin:10px 0;padding:8px 12px;background:#1a1a2e;border-radius:6px;font-size:13px;color:#ccc;line-height:1.6;'></div>";
    html += "<script>"
           "var us=document.querySelector('select[name=unit_system]'),ud=document.getElementById('unit-summary');"
           "var info=["
           "'Speed: km/h &bull; Temp: &deg;C &bull; Pressure: bar &bull; Depth: m &bull; Volume: L',"
           "'Speed: mph &bull; Temp: &deg;F &bull; Pressure: PSI &bull; Depth: ft &bull; Volume: US gal',"
           "'Speed: mph &bull; Temp: &deg;C &bull; Pressure: PSI &bull; Depth: ft &bull; Volume: UK gal',"
           "'Speed: kn &bull; Temp: &deg;C &bull; Pressure: bar &bull; Depth: m &bull; Volume: L',"
           "'Speed: kn &bull; Temp: &deg;F &bull; Pressure: PSI &bull; Depth: ft &bull; Volume: US gal',"
           "'Speed: kn &bull; Temp: &deg;C &bull; Pressure: PSI &bull; Depth: ft &bull; Volume: UK gal'"
           "];"
           "function uu(){ud.innerHTML=info[us.value]||'';}"
           "us.addEventListener('change',uu);uu();"
           "</script>";
    html += "<div style='text-align:center;margin-top:12px;'><button class='tab-btn' type='submit' style='padding:10px 18px;'>Save</button></div>";
    html += "</form>";
    html += "<p style='text-align:center; margin-top:10px;'><a href='/'>Back</a></p>";
    html += "</div></div></body></html>";
    config_server.send(200, "text/html", html);
}

void handle_save_device() {
    if (config_server.method() == HTTP_POST) {
        // Read and apply posted values
        uint16_t asc = (uint16_t)config_server.arg("auto_scroll").toInt();

        auto_scroll_sec = asc;
        // Apply auto-scroll at runtime
        set_auto_scroll_interval(auto_scroll_sec);

        // Screen off timeout
        uint16_t sot = (uint16_t)config_server.arg("screen_off_timeout").toInt();
        // Only accept the allowed values; anything else → always on
        if (sot != 1 && sot != 5 && sot != 10 && sot != 30) sot = 0;
        screen_off_timeout_min = sot;

        // No data after
        if (config_server.hasArg("data_timeout")) {
            const long dt = config_server.arg("data_timeout").toInt();
            if (dt >= 0 && dt <= DATA_TIMEOUT_MAX_SEC) data_timeout_sec = (uint16_t)dt;
        }

        // Rotate 180°: an unchecked checkbox isn't posted at all, so absence = off.
        // The rotation itself is applied by loop(), not here (LVGL isn't safe
        // to touch from an HTTP handler).
        bool rot = config_server.hasArg("rotate_180");
        if (rot != display_rotate_180) {
            display_rotate_180 = rot;
            g_pending_rotation_apply = true;
        }

        // Brightness level
        uint8_t bl = (uint8_t)config_server.arg("brightness_lv").toInt();
        if (is_board_v4()) {
            int bl_raw = config_server.arg("brightness_lv").toInt();
            if (bl_raw > 200) bl_raw = 200;
            if (bl_raw < 10) bl_raw = 10;
            bl = (uint8_t)bl_raw;
        } else {
            if (bl > 3) bl = 0;
        }
        set_brightness_level(bl);

        // Unit system
        uint16_t us = (uint16_t)config_server.arg("unit_system").toInt();
        if (us > 5) us = 3; // default to nautical metric
        unit_system = (UnitSystem)us;

        // Own MMSI
        saved_own_mmsi = config_server.arg("own_mmsi");
        g_own_mmsi = (uint32_t)saved_own_mmsi.toInt();

        // Persist settings
        save_preferences();

        // Redirect back to device page
        config_server.sendHeader("Location", "/device", true);
        config_server.send(302, "text/plain", "");
        return;
    }
    config_server.send(405, "text/plain", "Method Not Allowed");
}

// Needle style WebUI handlers
extern uint32_t g_needle_preview_until;         // main.cpp: show needles even with no data
static const uint32_t NEEDLE_PREVIEW_MS = 60000;

void handle_needles_page() {
    g_needle_preview_until = millis() + NEEDLE_PREVIEW_MS;
    if (config_server.method() != HTTP_GET) {
        config_server.send(405, "text/plain", "Method Not Allowed");
        return;
    }
    int screen = 0;
    int gauge = 0;
    if (config_server.hasArg("screen")) screen = config_server.arg("screen").toInt();
    if (config_server.hasArg("gauge")) gauge = config_server.arg("gauge").toInt();
    if (screen < 0) screen = 0; if (screen >= NUM_SCREENS) screen = NUM_SCREENS - 1;
    if (gauge < 0) gauge = 0; if (gauge > 1) gauge = 0;
    NeedleStyle s = get_needle_style(screen, gauge);

    String html = "<html><head>";
    html += STYLE;
    html += "<title>Needle Styles</title></head><body><div class='container'>";
    html += "<div class='tab-content'>";
    html += "<h2>Needle Styles</h2>";
    html += "<form method='POST' action='/save-needles'>";
    // Screen/gauge selectors. Changing either reloads the page so the fields
    // show that needle's settings (otherwise Save would copy the old values).
    auto typeName = [&](int s) -> String {
        return String(display_type_name(screen_configs[s].display_type));
    };
    const char* reload = " onchange=\"location='/needles?screen='+this.form.screen.value+'&gauge='+this.form.gauge.value\"";
    html += "<div class='form-row'><label>Screen:</label><select name='screen'" + String(reload) + ">";
    for (int i = 0; i < NUM_SCREENS; ++i) {
        // keep option value 0-based for backend, show 1-based to user
        html += "<option value='" + String(i) + "'" + String(i==screen?" selected":"") + ">" + String(i+1) + " - " + typeName(i) + "</option>";
    }
    html += "</select></div>";
    html += "<div class='form-row'><label>Gauge:</label><select name='gauge'" + String(reload) + ">";
    html += "<option value='0'" + String(gauge==0?" selected":"") + ">Top</option>";
    html += "<option value='1'" + String(gauge==1?" selected":"") + ">Bottom</option>";
    html += "</select></div>";
    // Say when this needle isn't shown, so changes here don't seem to do nothing
    {
        int t = screen_configs[screen].display_type;
        String n = String(screen + 1);
        String note;
        if (t == DISPLAY_TYPE_GAUGE_NUMBER && gauge == 1)
            note = "Screen " + n + " is a Gauge + Value screen, which has only the top needle.";
        else if (t == DISPLAY_TYPE_GAUGE && gauge == 1 && !screen_configs[screen].show_bottom)
            note = "The bottom gauge is switched off on screen " + n + ", so this needle isn't shown.";
        else if (t != DISPLAY_TYPE_GAUGE && t != DISPLAY_TYPE_GAUGE_NUMBER)
            note = "Screen " + n + " is a " + typeName(screen) + " screen, which doesn't use gauge needles.";
        if (note.length()) {
            html += "<p style='background:#fff3e0;color:#333;border:1px solid #ffcc80;border-radius:6px;padding:8px 10px;margin:8px 0;'>"
                    + note + " Settings saved here are kept and used if the screen is changed to a gauge.</p>";
        }
    }
    // Color
    html += "<div class='form-row'><label>Color:</label><input name='color' type='color' value='" + s.color + "'></div>";
    // Width
    html += "<div class='form-row'><label>Width (px):</label><input name='width' type='number' min='1' max='64' value='" + String(s.width) + "'></div>";
    // Inner/Outer radii
    html += "<div class='form-row'><label>Inner radius (px):</label><input name='inner' type='number' min='0' max='800' value='" + String(s.inner) + "'></div>";
    html += "<div class='form-row'><label>Outer radius (px):</label><input name='outer' type='number' min='0' max='800' value='" + String(s.outer) + "'></div>";
    // Center X/Y
    html += "<div class='form-row'><label>Center X:</label><input name='cx' type='number' min='0' max='1000' value='" + String(s.cx) + "'> - (Default 240)</div>";
    html += "<div class='form-row'><label>Center Y:</label><input name='cy' type='number' min='0' max='1000' value='" + String(s.cy) + "'> - (Default 240)</div>";
    // Rounded / gradient / foreground
    html += "<div class='form-row'><label>Rounded ends:</label><input name='rounded' type='checkbox'" + String(s.rounded?" checked":"") + "></div>";
    html += "<div class='form-row'><label>Foreground:</label><input name='fg' type='checkbox'" + String(s.foreground?" checked":"") + "></div>";

    html += "<div style='text-align:center;margin-top:12px;'><button class='tab-btn' type='submit' style='padding:10px 18px;'>Save & Preview</button></div>";
    html += "</form>";
    html += "<p style='text-align:center; margin-top:10px;'><a href='/'>Back</a></p>";
    html += "</div></div></body></html>";
    config_server.send(200, "text/html", html);
    // Show the screen whose needle is being edited (after the reply is sent,
    // as switching screens while sending raced LVGL DMA with TCP buffers)
    ui_set_screen(screen + 1);   // 1-based
}

void handle_save_needles() {
    g_needle_preview_until = millis() + NEEDLE_PREVIEW_MS;
    if (config_server.method() != HTTP_POST) {
        config_server.send(405, "text/plain", "Method Not Allowed");
        return;
    }
    int screen = config_server.arg("screen").toInt();
    int gauge = config_server.arg("gauge").toInt();
    if (screen < 0) screen = 0; if (screen >= NUM_SCREENS) screen = 0;
    if (gauge < 0 || gauge > 1) gauge = 0;
    String color = config_server.hasArg("color") ? config_server.arg("color") : String("#FFFFFF");
    int width = config_server.hasArg("width") ? config_server.arg("width").toInt() : 8;
    int inner = config_server.hasArg("inner") ? config_server.arg("inner").toInt() : 142;
    int outer = config_server.hasArg("outer") ? config_server.arg("outer").toInt() : 200;
    int cx = config_server.hasArg("cx") ? config_server.arg("cx").toInt() : 240;
    int cy = config_server.hasArg("cy") ? config_server.arg("cy").toInt() : 240;
    bool rounded = config_server.hasArg("rounded");
    bool gradient = config_server.hasArg("gradient");
    bool fg = config_server.hasArg("fg");

    // clamp sensible ranges
    if (width < 1) width = 1; if (width > 64) width = 64;
    if (inner < 0) inner = 0; if (inner > 2000) inner = 2000;
    if (outer < 0) outer = 0; if (outer > 2000) outer = 2000;
    if (cx < 0) cx = 0; if (cx > 2000) cx = 2000;
    if (cy < 0) cy = 0; if (cy > 2000) cy = 2000;

    save_needle_style_from_args(screen, gauge, color, (uint16_t)width, (int16_t)inner, (int16_t)outer, (uint16_t)cx, (uint16_t)cy, rounded, gradient, fg);

    // Apply immediately
    apply_all_needle_styles();

    // Redirect back to needles page for the same screen/gauge
    String redirect = "/needles?screen=" + String(screen) + "&gauge=" + String(gauge);
    config_server.sendHeader("Location", redirect, true);
    config_server.send(302, "text/plain", "");
}


// ── Rejoining WiFi ───────────────────────────────────────────────────
// Set once WiFi has connected at start-up. If it never did, the display is
// running its setup hotspot, which this leaves alone.
static bool s_wifi_sta_ok = false;

// Called from loop(). If the connection drops (router restarted, out of
// range) and the WiFi library doesn't get it back, ask again once a minute.
// Otherwise the display could stay off the network until it was restarted.
void wifi_keepalive() {
    if (!s_wifi_sta_ok || WiFi.getMode() != WIFI_STA) return;
    static bool down = false;
    static uint32_t down_ms = 0, last_try = 0;
    const uint32_t now = millis();
    if (WiFi.status() == WL_CONNECTED) {
        if (down) Serial.printf("[WiFi] Back after %u s, signal %d dBm, IP %s\n", (unsigned)((now - down_ms) / 1000),
                                (int)WiFi.RSSI(), WiFi.localIP().toString().c_str());
        down = false;
        return;
    }
    if (!down) {
        down = true;
        down_ms = last_try = now;
        Serial.println("[WiFi] Connection lost");
        return;
    }
    if (now - last_try < 60000 || g_wifi_scan_running) return;    // a rejoin would end the scan
    last_try = now;
    Serial.println("[WiFi] Still not connected, trying again");
    WiFi.reconnect();
}

void setup_network() {
    Serial.begin(115200);
    delay(100);
    Serial.printf("Flash size (ESP.getFlashChipSize()): %u bytes\n", ESP.getFlashChipSize());
    // SPIFFS is not used by this firmware. It used to be mounted here with
    // format-on-fail, which after a full erase spent ~35 s formatting the
    // empty partition on first boot, with the display stuck.
    // Note: Do not load preferences here; caller should load before UI init when required.
    // WiFi connect or AP fallback
    WiFi.mode(WIFI_STA);
    // If a hostname is configured, set it before connecting so DHCP uses it
    if (saved_hostname.length() > 0) {
        WiFi.setHostname(saved_hostname.c_str());
        Serial.println("[WiFi] Hostname set to: " + saved_hostname);
    }
    WiFi.begin(saved_ssid.c_str(), saved_password.c_str());
    Serial.print("Connecting to WiFi");
    int tries = 0;
    while (WiFi.status() != WL_CONNECTED && tries < (int)wifi_wait_sec * 2) {
        delay(500);
        Serial.print(".");
        tries++;
        // Silence buzzer during WiFi wait — setup() may have left BEE_EN/PIN6
        // HIGH if the I2C expander direction write failed after a crash-reboot.
        if (is_board_v4()) {
            uint8_t cur_dir;
            if (I2C_Read_EXIO_safe(exio_dir_reg(), &cur_dir) && cur_dir != CH32V003_DIR_SAFE) {
                I2C_Write_EXIO(exio_dir_reg(), CH32V003_DIR_SAFE);
            }
        } else {
            Set_EXIOS(Read_EXIOS(exio_output_reg()) & (uint8_t)~(1 << (EXIO_PIN6 - 1)));
            Mode_EXIOS(0x00);
        }
    }
    if (WiFi.status() == WL_CONNECTED) {
        s_wifi_sta_ok = true;
        // Disable power-save so the radio stays awake between loop() calls.
        WiFi.setSleep(false);
        Serial.printf("\nWiFi connected! Signal %d dBm (-50 good, -70 weak, -80 poor)\n", (int)WiFi.RSSI());
        Serial.print("IP: ");
        Serial.println(WiFi.localIP());
        // Start mDNS responder so device can be reached by hostname.local
        if (saved_hostname.length() > 0) {
            if (MDNS.begin(saved_hostname.c_str())) {
                Serial.println("[mDNS] Responder started for: " + saved_hostname + ".local");
            } else {
                Serial.println("[mDNS] Failed to start mDNS responder");
            }
        }
    } else {
        Serial.println("\nWiFi failed, starting AP mode");
        WiFi.mode(WIFI_AP);
        WiFi.softAP("ESP32-7inchDisplay", "12345678");
        // Disable modem sleep in AP mode — keeps the radio awake for pings
        // and web page requests (avoids intermittent packet loss).
        WiFi.setSleep(false);
        Serial.print("AP IP: ");
        Serial.println(WiFi.softAPIP());
    }
    // Show fallback error screen if needed (after config load, before UI init)
    show_fallback_error_screen_if_needed();

    // Register web UI routes and start server
    config_server.on("/", handle_root);
    config_server.on("/gauges", handle_gauges_page);
    config_server.on("/gauges/ping", []() {
        g_config_page_last_seen = millis();
        config_server.send(204);
    });
    config_server.on("/gauges/close", []() {
        Serial.println("[CFG] Config page closed (explicit), resuming");
        g_config_page_last_seen = 0;
        if (is_signalk_ws_paused() && !g_signalk_ws_resume_pending)
            resume_signalk_ws();
        resume_n2k_updates();
        config_server.send(204);
    });
    config_server.on("/gauges/screen", handle_gauges_screen);
    config_server.on("/gauges/switch", []() {
        // Lightweight endpoint: switch physical display to requested screen.
        // Called by showScreenTab() on every tab click, even when the fragment
        // is served from the JS cache and no full /gauges/screen request is made.
        int s = config_server.arg("s").toInt();
        if (s >= 0 && s < NUM_SCREENS) {
            g_config_page_last_seen = millis();
            ui_set_screen(s + 1);  // 1-based
        }
        config_server.send(204);
    });
    config_server.on("/save-gauges", HTTP_POST, handle_save_gauges);
    config_server.on("/needles", handle_needles_page);
    config_server.on("/save-needles", HTTP_POST, handle_save_needles);
    // Assets manager page and upload/delete handlers
    config_server.on("/assets", handle_assets_page);
    config_server.on("/assets/upload", HTTP_POST, handle_assets_upload_post, handle_assets_upload);
    config_server.on("/assets/delete", HTTP_POST, handle_assets_delete);
    config_server.on("/network", handle_network_page);
    config_server.on("/save-wifi", HTTP_POST, handle_save_wifi);
    config_server.on("/scan-wifi", HTTP_GET, handle_scan_wifi);
    config_server.on("/scan-wifi-results", HTTP_GET, handle_scan_wifi_results);
    config_server.on("/data", handle_data_page);
    config_server.on("/save-n2k", HTTP_POST, handle_save_n2k);
    config_server.on("/save-0183", HTTP_POST, handle_save_0183);
    imu_register_routes(config_server);       // /save-i2c, /i2c/status
    config_backup_register_routes(config_server);   // /backup, /config/export, /config/import
    config_server.on("/nmea0183/log", HTTP_GET, []() {
        uint32_t since = config_server.hasArg("since") ? (uint32_t)strtoul(config_server.arg("since").c_str(), nullptr, 10) : 0;
        config_server.sendHeader("Cache-Control", "no-store");
        config_server.send(200, "application/json", nmea0183_log_json(since));
    });
    config_server.on("/sources", HTTP_GET, handle_sources_page);
    config_server.on("/n2k-sources", HTTP_GET, handle_n2k_sources);
    // When each data field last arrived, for the line under the field dropdowns
    config_server.on("/field-ages", HTTP_GET, []() {
        String j = "{\"demo\":[";
        if (n2k_demo_selected()) j += "\"n2k\",";
        if (nmea0183_settings().port == NMEA0183_PORT_DEMO) j += "\"n0183\",";
        if (imu_source() == IMU_SRC_DEMO) j += "\"i2c\",";
        if (j.endsWith(",")) j.remove(j.length() - 1);
        j += "],\"f\":" + field_ages_json() + "}";
        config_server.sendHeader("Cache-Control", "no-store");
        config_server.send(200, "application/json", j);
    });
    config_server.on("/n2k-stats", HTTP_GET, []() {
        String json = "{\"pgns\":" + String(get_n2k_msg_count());
        if (n2k_off_selected()) {
            json += ",\"src\":\"off\"";
        } else if (n2k_demo_selected()) {
            json += ",\"src\":\"demo\",\"demo\":\"" + json_escape(nmea_demo_n2k_status()) + "\"";
        } else if (n2k_gw_enabled()) {
            json += ",\"src\":\"wifi\",\"gw\":\"" + json_escape(n2k_gw_status()) + "\"";
            json += ",\"bad\":" + String(n2k_gw_bad_lines());
        } else {
            json += ",\"src\":\"can\"";
        }
        json += "}";
        config_server.send(200, "application/json", json);
    });
    config_server.on("/device", handle_device_page);
    config_server.on("/save-device", HTTP_POST, handle_save_device);
    config_server.on("/test-gauge", HTTP_POST, handle_test_gauge);
    config_server.on("/toggle-test-mode", HTTP_POST, handle_toggle_test_mode);
    config_server.on("/set-screen", handle_set_screen);
    config_server.on("/nvs_test", HTTP_GET, handle_nvs_test);
    config_server.on("/update", HTTP_GET,  handle_ota_page);
    config_server.on("/update", HTTP_POST, handle_ota_post, handle_ota_upload);
    config_server.on("/api/imu_calibrate", HTTP_POST, []() {
        // ?s=N from a Navigation screen: level from that screen's pitch / roll sources
        int s = config_server.hasArg("s") ? config_server.arg("s").toInt() : -1;
        if (s >= 0 && s < NUM_SCREENS && screen_configs[s].display_type == DISPLAY_TYPE_NAV) {
            float p, r;
            if (!nav_read_attitude(s, &p, &r)) {
                config_server.send(200, "text/plain", "No pitch or roll data from this screen's saved sources, so the level was not changed.");
                return;
            }
            attitude_set_level_from(p, r, screen_configs[s].nav_att_path[0], screen_configs[s].nav_att_path[1]);
            config_server.send(200, "text/plain", "Level set: current pitch and roll saved as the zero reference.");
            return;
        }
        // From an Attitude screen: its chosen pitch / roll sources
        if (s >= 0 && s < NUM_SCREENS && screen_configs[s].display_type == DISPLAY_TYPE_ATTITUDE) {
            float v[2] = {NAN, NAN};
            for (int k = 0; k < 2; k++) {              // ATT_SRC_PITCH, ATT_SRC_ROLL
                String p = screen_src_path(s, k);
                if (!p.length()) continue;
                float x = get_fresh_value_by_path(p, NAV_STALE_MS);
                if (isnan(x)) continue;
                String u = get_sensor_unit_by_path(p);
                v[k] = convert_unit(x, u, p, u);       // rad → degrees
            }
            if (isnan(v[0]) && isnan(v[1])) {
                config_server.send(200, "text/plain", "No pitch or roll data from this screen's saved sources, so the level was not changed.");
                return;
            }
            attitude_set_level_from(v[0], v[1], screen_src_path(s, 0).c_str(), screen_src_path(s, 1).c_str());
            config_server.send(200, "text/plain", "Level set: current pitch and roll saved as the zero reference.");
            return;
        }
        attitude_calibrate_level();
        config_server.send(200, "text/plain", "Level set — current N2K attitude saved as zero reference.");
    });
    config_server.on("/api/imu_clear", HTTP_POST, []() {
        attitude_clear_calibration();
        config_server.send(200, "text/plain", "Level cleared — now using raw N2K attitude data.");
    });
    // Dial screen: start its highest / lowest again (only data; no LVGL)
    config_server.on("/api/dial_reset", HTTP_POST, []() {
        int s = config_server.hasArg("s") ? config_server.arg("s").toInt() : -1;
        int u = config_server.hasArg("u") ? config_server.arg("u").toInt() : 0;
        if (s < 0 || s >= NUM_SCREENS || u < 0 || u > 1) { config_server.send(400, "text/plain", "bad screen"); return; }
        dial_peak_reset(s, u);
        config_server.send(200, "text/plain", "ok");
    });
    config_server.begin();
    Serial.println("[WebServer] Configuration web UI started on port 80");
    // handleClient() is called from loop() on Core 1.
    // Do NOT run a Core 0 task for this: the WiFi stack also runs on Core 0 and
    // races on internal WiFiClient state, causing LoadProhibited crashes in
    // WiFiClientRxBuffer::read(). Core 1 is safe because WiFi is Core 0-only.

    // Cache the SD asset list now, before any HTTP requests arrive.
    // This avoids running the SD scan inside the HTTP handler where SD/WiFi
    // DMA contention on ESP32-S3 causes the SK WebSocket to drop.
    scan_sd_assets();
}

bool is_wifi_connected() {
    return WiFi.status() == WL_CONNECTED;
}

String get_signalk_server_ip() {
    return saved_signalk_ip;
}

uint16_t get_signalk_server_port() {
    return saved_signalk_port;
}


String get_signalk_path_by_index(int idx) {
    if (idx >= 0 && idx < NUM_SCREENS * 2) return signalk_paths[idx];
    return "";
}

// Get SignalK paths needed by a single screen (0-based index)
std::vector<String> get_signalk_paths_for_screen(int s) {
    std::vector<String> paths;
    std::set<String> unique;
    if (s < 0 || s >= NUM_SCREENS) return paths;

    auto add = [&](const char* p) {
        String ps(p);
        if (ps.length() > 0 && unique.find(ps) == unique.end()) {
            unique.insert(ps);
            paths.push_back(ps);
        }
    };

    // Gauge paths (top = s*2, bottom = s*2+1)
    add(signalk_paths[s * 2].c_str());
    add(signalk_paths[s * 2 + 1].c_str());

    switch (screen_configs[s].display_type) {
        case DISPLAY_TYPE_GAUGE:
            break;
        case DISPLAY_TYPE_NUMBER:
            add(screen_configs[s].number_path);
            break;
        case DISPLAY_TYPE_DUAL:
            add(screen_configs[s].dual_top_path);
            add(screen_configs[s].dual_bottom_path);
            break;
        case DISPLAY_TYPE_QUAD:
        case DISPLAY_TYPE_HEX:
        case DISPLAY_TYPE_OCTO:
            for (int k = 0; k < multi_value_count(screen_configs[s].display_type); ++k)
                add(multi_slot_path(&screen_configs[s], k));
            break;
        case DISPLAY_TYPE_GAUGE_NUMBER:
            add(screen_configs[s].gauge_num_center_path);
            break;
        case DISPLAY_TYPE_DIAL:
            add(screen_configs[s].number_path);
            break;
        case DISPLAY_TYPE_DIAL2:
            add(screen_configs[s].number_path);
            add(screen_configs[s].dial2_path);
            break;
        case DISPLAY_TYPE_GRAPH:
            add(screen_configs[s].number_path);  // primary series uses number_path
            add(screen_configs[s].graph_path_2);
            break;
        case DISPLAY_TYPE_COMPASS:
            add(screen_configs[s].number_path);  // heading path
            add(screen_configs[s].quad_bl_path); // BL extra field
            add(screen_configs[s].quad_br_path); // BR extra field
            break;
        case DISPLAY_TYPE_POSITION:
            add("navigation.position");
            add("navigation.datetime");
            break;
        case DISPLAY_TYPE_NAV:
            for (int k = 0; k < NAV_FIELD_COUNT; ++k)
                if (strcmp(nav_field_path(&screen_configs[s], k), "0") != 0) add(nav_field_path(&screen_configs[s], k));
            for (int k = 0; k < 2; ++k)
                if (strcmp(screen_configs[s].nav_att_path[k], "0") != 0) add(screen_configs[s].nav_att_path[k]);
            break;
        case DISPLAY_TYPE_AIS:
            add("navigation.position");
            add("navigation.datetime");
            add("navigation.courseOverGroundTrue");
            add("navigation.speedOverGround");
            break;
    }
    return paths;
}

// Get all configured SignalK paths including gauges, number displays, and dual displays
// Returns unique paths only
std::vector<String> get_all_signalk_paths() {
    std::vector<String> all_paths;
    std::set<String> unique_paths;
    
    // Add gauge paths
    for (int i = 0; i < NUM_SCREENS * 2; i++) {
        String path = signalk_paths[i];
        if (path.length() > 0 && unique_paths.find(path) == unique_paths.end()) {
            unique_paths.insert(path);
            all_paths.push_back(path);
        }
    }
    
    // Add number display paths
    for (int s = 0; s < NUM_SCREENS; s++) {
        String path = String(screen_configs[s].number_path);
        if (path.length() > 0 && unique_paths.find(path) == unique_paths.end()) {
            unique_paths.insert(path);
            all_paths.push_back(path);
        }
    }
    
    // Add dual display paths (top and bottom)
    for (int s = 0; s < NUM_SCREENS; s++) {
        String top_path = String(screen_configs[s].dual_top_path);
        if (top_path.length() > 0 && unique_paths.find(top_path) == unique_paths.end()) {
            unique_paths.insert(top_path);
            all_paths.push_back(top_path);
        }
        
        String bottom_path = String(screen_configs[s].dual_bottom_path);
        if (bottom_path.length() > 0 && unique_paths.find(bottom_path) == unique_paths.end()) {
            unique_paths.insert(bottom_path);
            all_paths.push_back(bottom_path);
        }
    }
    
    // Add Quad / Hex / Octo value paths
    for (int s = 0; s < NUM_SCREENS; s++) {
        int count = multi_value_count(screen_configs[s].display_type);
        for (int k = 0; k < count; k++) {
            String path = String(multi_slot_path(&screen_configs[s], k));
            if (path.length() > 0 && unique_paths.find(path) == unique_paths.end()) {
                unique_paths.insert(path);
                all_paths.push_back(path);
            }
        }
    }
    
    // Add Navigation screen paths
    for (int s = 0; s < NUM_SCREENS; s++) {
        if (screen_configs[s].display_type != DISPLAY_TYPE_NAV) continue;
        for (int k = 0; k < NAV_FIELD_COUNT; k++) {
            String path = String(nav_field_path(&screen_configs[s], k));
            if (path.length() > 0 && path != "0" && unique_paths.find(path) == unique_paths.end()) {
                unique_paths.insert(path);
                all_paths.push_back(path);
            }
        }
    }

    // Add gauge+number display center paths
    for (int s = 0; s < NUM_SCREENS; s++) {
        String center_path = String(screen_configs[s].gauge_num_center_path);
        if (center_path.length() > 0 && unique_paths.find(center_path) == unique_paths.end()) {
            unique_paths.insert(center_path);
            all_paths.push_back(center_path);
        }
    }
    
    // Add graph display second series paths
    for (int s = 0; s < NUM_SCREENS; s++) {
        String graph_path_2 = String(screen_configs[s].graph_path_2);
        if (graph_path_2.length() > 0 && unique_paths.find(graph_path_2) == unique_paths.end()) {
            unique_paths.insert(graph_path_2);
            all_paths.push_back(graph_path_2);
        }
    }

    // Add navigation.position and navigation.datetime if any screen uses Position or AIS display
    {
        bool needs_nav = false;
        bool needs_cog_sog = false;
        for (int s = 0; s < NUM_SCREENS; s++) {
            if (screen_configs[s].display_type == DISPLAY_TYPE_POSITION) needs_nav = true;
            if (screen_configs[s].display_type == DISPLAY_TYPE_AIS) { needs_nav = true; needs_cog_sog = true; }
        }
        if (needs_nav) {
            String nav_pos = "navigation.position";
            if (unique_paths.find(nav_pos) == unique_paths.end()) {
                unique_paths.insert(nav_pos);
                all_paths.push_back(nav_pos);
            }
            String nav_dt = "navigation.datetime";
            if (unique_paths.find(nav_dt) == unique_paths.end()) {
                unique_paths.insert(nav_dt);
                all_paths.push_back(nav_dt);
            }
        }
        if (needs_cog_sog) {
            String nav_cog = "navigation.courseOverGroundTrue";
            if (unique_paths.find(nav_cog) == unique_paths.end()) {
                unique_paths.insert(nav_cog);
                all_paths.push_back(nav_cog);
            }
            String nav_sog = "navigation.speedOverGround";
            if (unique_paths.find(nav_sog) == unique_paths.end()) {
                unique_paths.insert(nav_sog);
                all_paths.push_back(nav_sog);
            }
        }
    }

    return all_paths;
}

void handle_test_gauge() {
    if (config_server.method() == HTTP_POST) {
        int screen = config_server.arg("screen").toInt();
        int gauge = config_server.arg("gauge").toInt();
        int point = config_server.arg("point").toInt();
        int angle = config_server.hasArg("angle") ? config_server.arg("angle").toInt() : gauge_cal[screen][gauge][point].angle;
        extern void test_move_gauge(int screen, int gauge, int angle);
        extern bool test_mode;
        test_mode = true;
        test_move_gauge(screen, gauge, angle);
        // Respond with 204 No Content so the UI does not change
        config_server.send(204, "text/plain", "");
    } else {
        config_server.send(405, "text/plain", "Method Not Allowed");
    }
}

void handle_set_screen() {
    if (config_server.method() == HTTP_GET) {
        int s = config_server.arg("screen").toInt();
        if (s < 1 || s > NUM_SCREENS) s = 1;
        // Call UI C API to change screen (1-5)
        ui_set_screen(s);
        // Redirect back to root so web UI reflects current screen
        config_server.sendHeader("Location", "/", true);
        config_server.send(302, "text/plain", "");
        return;
    }
    config_server.send(405, "text/plain", "Method Not Allowed");
}

void handle_nvs_test() {
    if (config_server.method() != HTTP_GET) {
        config_server.send(405, "text/plain", "Method Not Allowed");
        return;
    }
    String resp = "";
    esp_err_t err;
    nvs_handle_t nh;
    uint8_t blob[4] = { 0x12, 0x34, 0x56, 0x78 };
    err = nvs_open(PREF_NAMESPACE, NVS_READWRITE, &nh);
    Serial.printf("[NVS TEST] nvs_open -> %s (%d)\n", esp_err_to_name(err), err);
    resp += String("nvs_open: ") + (err == ESP_OK ? esp_err_to_name(err) : String(err)) + "\n";
    if (err == ESP_OK) {
        err = nvs_set_blob(nh, "test_blob", blob, sizeof(blob));
        Serial.printf("[NVS TEST] nvs_set_blob -> %s (%d)\n", esp_err_to_name(err), err);
        resp += String("nvs_set_blob: ") + (err == ESP_OK ? esp_err_to_name(err) : String(err)) + "\n";
        err = nvs_commit(nh);
        Serial.printf("[NVS TEST] nvs_commit -> %s (%d)\n", esp_err_to_name(err), err);
        resp += String("nvs_commit: ") + (err == ESP_OK ? esp_err_to_name(err) : String(err)) + "\n";

        uint8_t readbuf[4] = {0,0,0,0};
        size_t rsz = sizeof(readbuf);
        err = nvs_get_blob(nh, "test_blob", readbuf, &rsz);
        Serial.printf("[NVS TEST] nvs_get_blob -> %s (%d) size=%u\n", esp_err_to_name(err), err, (unsigned)rsz);
        resp += String("nvs_get_blob: ") + (err == ESP_OK ? esp_err_to_name(err) : String(err)) + " size=" + String(rsz) + "\n";
        if (err == ESP_OK) {
            char bstr[64];
            snprintf(bstr, sizeof(bstr), "read: %02X %02X %02X %02X\n", readbuf[0], readbuf[1], readbuf[2], readbuf[3]);
            Serial.printf("[NVS TEST] read bytes: %02X %02X %02X %02X\n", readbuf[0], readbuf[1], readbuf[2], readbuf[3]);
            resp += String(bstr);
        }
        nvs_close(nh);
    }
    config_server.send(200, "text/plain", resp);
}

// Assets manager: list files and show upload form
void handle_assets_page() {
    // Use cached file list — avoids SD scan during HTTP handling (SD/WiFi DMA conflict).
    // Merged icon + bg into a single list for display.
    config_server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    config_server.send(200, "text/html; charset=utf-8", "");
    String html;
    html.reserve(8192);  // >4096 → PSRAM via SPIRAM threshold
    auto flush = [&]() {
        if (html.length() > 0) {
            config_server.sendContent(html);
            html.clear();
            // Do NOT call Lvgl_Loop() here — re-entrant heap corruption.
        }
    };
    html = "<!DOCTYPE html><html><head>";
    html += STYLE;
    html += "<title>Assets Manager</title></head><body><div class='container'>";
    html += "<div class='tab-content'>";
    html += "<h2>Assets Manager</h2>";
    // Upload form (styled)
    html += "<div class='assets-uploader'><form method='POST' action='/assets/upload' enctype='multipart/form-data' style='display:flex;gap:8px;align-items:center;'>";
    html += "<input type='file' name='file' accept='image/png,image/jpeg,image/bmp,image/gif'>";
    html += "<input type='submit' value='Upload' class='tab-btn'>";
    html += "</form></div>";
    flush();
    html += "<h3>Files in /assets</h3>";
    html += "<table class='file-table'><tr><th>Name</th><th>Actions</th></tr>";
    // Use cached file list — no SD access during HTTP handling
    auto addRow = [&](const String& path) {
        // path is like "S://assets/foo.bin" — extract basename
        String bname = path;
        int sl = bname.lastIndexOf('/');
        if (sl >= 0) bname = bname.substring(sl + 1);
        String sdpath = String("/assets/") + bname;
        html += "<tr><td>" + bname + "</td>";
        html += "<td class='file-actions'><form method='POST' action='/assets/delete'><input type='hidden' name='file' value='" + bname + "'>";
        html += "<input type='submit' value='Delete' class='tab-btn' onclick='return confirm(\"Delete " + bname + "?\")'></form>";
        html += " <a href='S:" + sdpath + "' target='_blank' class='tab-btn' style='padding:6px 10px;text-decoration:none;'>Download</a></td></tr>";
        flush();
    };
    for (const auto& f : g_bgFiles)   addRow(f);
    for (const auto& f : g_iconFiles) addRow(f);
    html += "</table>";
    html += "<p style='text-align:center; margin-top:12px;'><a href='/'>Back</a></p>";
    html += "</div></div></body></html>";
    flush();
    config_server.sendContent(""); // terminate chunked transfer encoding
}

// Upload handler: called during multipart upload
static File assets_upload_file;
// POSIX FILE* fallback when `SD_MMC.open` cannot open the desired path
static FILE *assets_upload_fp = NULL;
// Why the last asset upload failed ("" = it worked), shown by handle_assets_upload_post()
static String assets_upload_error;
static String assets_upload_path;

static void assets_upload_close(bool remove_partial) {
    if (assets_upload_file) { assets_upload_file.flush(); assets_upload_file.close(); }
    if (assets_upload_fp) { fclose(assets_upload_fp); assets_upload_fp = NULL; }
    if (remove_partial && assets_upload_path.length() && SD_MMC.exists(assets_upload_path)) {
        SD_MMC.remove(assets_upload_path);
    }
}

void handle_assets_upload() {
    HTTPUpload& upload = config_server.upload();
    if (upload.status == UPLOAD_FILE_START) {
        assets_upload_error = "";
        assets_upload_path = "";
        String filename = upload.filename;
        // sanitize filename: remove paths
        int slash = filename.lastIndexOf('/');
        if (slash >= 0) filename = filename.substring(slash + 1);
        if (filename.length() == 0) { assets_upload_error = "No file was selected."; return; }
        String path = String("/assets/") + filename;
        Serial.printf("[ASSETS] Upload start: %s -> %s\n", upload.filename.c_str(), path.c_str());
        if (SD_MMC.cardType() == CARD_NONE) {
            assets_upload_error = "No SD card found. Insert a FAT32-formatted card (exFAT isn't supported) and restart the display.";
            Serial.println("[ASSETS] No SD card");
            return;
        }
        // A new or blank card has no /assets folder yet, and opening a file
        // inside a missing folder fails, so create it first.
        if (!SD_MMC.exists("/assets") && !SD_MMC.mkdir("/assets")) {
            assets_upload_error = "Couldn't create the assets folder on the SD card. Check the card isn't full or write-protected.";
            Serial.println("[ASSETS] mkdir /assets failed");
            return;
        }
        // open file for write (overwrite)
        assets_upload_file = SD_MMC.open(path, FILE_WRITE);
        if (!assets_upload_file) {
            // Try POSIX fopen on /sdcard prefix (SDSPI mount uses /sdcard)
            String alt = String("/sdcard") + path;
            assets_upload_fp = fopen(alt.c_str(), "wb");
        }
        if (!assets_upload_file && !assets_upload_fp) {
            assets_upload_error = "Couldn't save the file on the SD card. Check the card isn't full or write-protected.";
            Serial.printf("[ASSETS] Failed to open %s for writing\n", path.c_str());
            return;
        }
        assets_upload_path = path;
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (assets_upload_error.length()) return;
        size_t written = 0;
        if (assets_upload_file) written = assets_upload_file.write(upload.buf, upload.currentSize);
        else if (assets_upload_fp) written = fwrite(upload.buf, 1, upload.currentSize, assets_upload_fp);
        if (written != upload.currentSize) {
            assets_upload_error = "Writing to the SD card failed part way through. The card may be full.";
            Serial.println("[ASSETS] Short write");
            assets_upload_close(true);
        }
    } else if (upload.status == UPLOAD_FILE_END) {
        bool failed = assets_upload_error.length() > 0;
        assets_upload_close(failed);
        if (!failed) {
            Serial.printf("[ASSETS] Upload finished: %s (%u bytes)\n", upload.filename.c_str(), (unsigned)upload.totalSize);
        }
    } else if (upload.status == UPLOAD_FILE_ABORTED) {
        assets_upload_error = "The upload was interrupted before it finished.";
        assets_upload_close(true);
    }
}

// Final POST handler after upload completes (redirect back)
void handle_assets_upload_post() {
    bool ok = assets_upload_error.length() == 0;
    if (ok) scan_sd_assets(); // refresh cached file list after new upload
    String html = "<!DOCTYPE html><html><head>";
    html += STYLE;
    html += "<title>Upload</title></head><body><div class='container'>";
    if (ok) {
        html += "<h3>Upload complete</h3>";
    } else {
        html += "<h3>Upload failed</h3>";
        html += "<p>" + assets_upload_error + "</p>";
    }
    html += "<p><a href='/assets'>Back to Assets</a></p>";
    html += "</div></body></html>";
    config_server.send(ok ? 200 : 500, "text/html", html);
}

void handle_assets_delete() {
    if (config_server.method() != HTTP_POST) { config_server.send(405, "text/plain", "Method Not Allowed"); return; }
    String fname = config_server.arg("file");
    if (fname.length() == 0) { config_server.send(400, "text/plain", "Missing file parameter"); return; }
    // sanitize
    if (fname.indexOf("..") != -1 || fname.indexOf('/') != -1 || fname.indexOf('\\') != -1) {
        config_server.send(400, "text/plain", "Invalid filename"); return;
    }
    String path = String("/assets/") + fname;
    if (SD_MMC.exists(path)) {
        bool ok = SD_MMC.remove(path);
        Serial.printf("[ASSETS] Delete %s -> %d\n", path.c_str(), ok);
        scan_sd_assets(); // refresh cached file list after delete
    }
    // redirect back
    config_server.sendHeader("Location", "/assets");
    config_server.send(303, "text/plain", "");
}

// ---------------------------------------------------------------------------
// OTA firmware update handlers
// ---------------------------------------------------------------------------
// Checks each upload is an app update for this display (see ota_guard.h)
static OtaGuard ota_guard;

void handle_ota_upload() {
    HTTPUpload& upload = config_server.upload();
    if (upload.status == UPLOAD_FILE_START) {
        Serial.printf("[OTA] Start: %s\n", upload.filename.c_str());
        ota_guard.begin();
        // UPDATE_SIZE_UNKNOWN lets the Update library size from the partition table
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
            Update.printError(Serial);
        }
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        esp_task_wdt_reset();
        if (!ota_guard.feed(upload.buf, upload.currentSize)) {
            // Wrong kind of file: stop here, nothing more is written.
            if (Update.isRunning()) {
                Serial.printf("[OTA] Rejected: %s\n", ota_guard.message());
                Update.abort();
            }
            return;
        }
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
            Update.printError(Serial);
        }
    } else if (upload.status == UPLOAD_FILE_END) {
        esp_task_wdt_reset();   // end() verifies hash — can take a moment
        if (!ota_guard.finish()) {
            Serial.printf("[OTA] Rejected: %s\n", ota_guard.message());
            if (Update.isRunning()) Update.abort();
        } else if (Update.end(true)) {
            Serial.printf("[OTA] Success: %u bytes\n",
                          (unsigned)upload.totalSize);
        } else {
            Update.printError(Serial);
        }
    }
}

void handle_ota_post() {
    const char* rejected = ota_guard.message();
    bool ok = !rejected && !Update.hasError();
    String html = "<!DOCTYPE html><html><head>";
    html += "<meta charset='UTF-8'>";
    if (ok) html += "<meta http-equiv='refresh' content='20;url=/'>";
    html += STYLE;
    html += "<title>OTA Update</title></head><body><div class='container'>";
    if (ok) {
        html += "<h3>Update successful</h3>";
        html += "<p>Device is rebooting&hellip; page will reload in 20 seconds.</p>";
    } else {
        html += "<h3>Update FAILED</h3>";
        html += "<p>" + String(rejected ? rejected : Update.errorString()) + "</p>";
        if (rejected) html += "<p>Nothing was changed. The display is still running its current firmware.</p>";
        html += "<p><a href='/update'>Try again</a></p>";
    }
    html += "</div></body></html>";
    config_server.send(ok ? 200 : 500, "text/html", html);

    if (ok) {
        // Flush TCP before we kill the radio — client must receive the page first.
        config_server.client().flush();
        delay(200);

        // Turn off backlight and stop the display before restarting.
        // On ESP32-S3 the RGB panel uses continuous GDMA; if a DMA transfer
        // is in-flight when esp_restart() is called, the hardware can hang
        // and the restart never completes — visible as the device freezing
        // with the screen still lit after an OTA upload.
        extern void Set_Backlight(uint8_t);
        Set_Backlight(0);
        extern esp_lcd_panel_handle_t panel_handle;
        if (panel_handle) esp_lcd_panel_disp_on_off(panel_handle, false);
        delay(200);

        Serial.println("[OTA] Restarting...");
        Serial.flush();
        esp_restart();
    }
}

void handle_ota_page() {
    // Show running partition and free space so the user can sanity-check
    const esp_partition_t* running = esp_ota_get_running_partition();
    const esp_partition_t* next    = esp_ota_get_next_update_partition(NULL);
    char info[128];
    snprintf(info, sizeof(info),
             "Running: %s @ 0x%06lX (%lu KB) — Next: %s @ 0x%06lX",
             running ? running->label : "?",
             running ? (unsigned long)running->address : 0UL,
             running ? (unsigned long)(running->size / 1024) : 0UL,
             next    ? next->label : "none",
             next    ? (unsigned long)next->address : 0UL);

    String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
    html += STYLE;
    html += "<title>OTA Firmware Update</title></head><body><div class='container'>";
    html += "<h2>Firmware Update</h2>";
    html += "<p style='font-size:0.85em;color:#888'>" + String(info) + "</p>";
    html += ota_check_html("seven-inch-nmea", FW_VERSION);
    html += "<h3>Or upload a file</h3>";
    html += "<form method='POST' action='/update' enctype='multipart/form-data'>";
    html += "<p>Select the <b>update file</b> for this display, named <code>ota-marine-display-....bin</code>, "
            "from the <a href='https://github.com/Boatingwiththebaileys/Marine-Displays/releases' target='_blank'>GitHub releases</a>. "
            "The installer files (<code>marine-display-....bin</code> without <code>ota-</code>) won't work here.</p>";
    html += "<input type='file' name='firmware' accept='.bin' required style='margin-bottom:12px'><br>";
    html += "<input type='submit' value='Upload &amp; Flash' "
            "onclick=\"this.disabled=true;this.value='Flashing&hellip;';this.form.submit()\">";
    html += "</form>";
    html += "<p style='margin-top:20px'><a href='/'>&#8592; Back</a></p>";
    html += "</div></body></html>";
    config_server.send(200, "text/html", html);
}
