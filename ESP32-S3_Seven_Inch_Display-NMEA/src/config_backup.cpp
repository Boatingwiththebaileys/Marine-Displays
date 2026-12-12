// config_backup.cpp — save the whole configuration as JSON and load it back
// (see config_backup.h)

#include "config_backup.h"
#include "network_setup.h"          // web_page_style, LABEL_SLOTS, gauge_cal, globals
#include "screen_config_c_api.h"
#include "needle_style.h"
#include "n2k_gateway.h"
#include "nmea0183.h"
#include "stw_calibration.h"
#include "imu_calibration.h"        // imu_cal_clear_all
#include "unit_convert.h"           // UnitSystem
#include "signalk_config.h"         // data_timeout_sec
#include "version.h"                // FW_VERSION
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include "SD_Card.h"                // SD_MMC: this board's SD card (on SPI, see SD_Card.h)
#include <nvs.h>
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <vector>
#include <new>

// ── Settings that live in other files ─────────────────────────────────────
extern String saved_ssid, saved_password, saved_signalk_ip, saved_hostname, saved_own_mmsi;
extern uint16_t saved_signalk_port, wifi_wait_sec;
extern String signalk_paths[NUM_SCREENS * 2];
extern String g_custom_labels[NUM_SCREENS * LABEL_SLOTS];
extern uint8_t LCD_Backlight;
extern const char* PREF_NAMESPACE;          // screen settings in NVS ("gaugeconfig")

static const char* FILE_KIND = "marine-display-config";
static const int   FILE_VERSION = 1;
static const char* BOARD = "ESP32-S3 7 inch (800x480)";
static const size_t MAX_UPLOAD = 512 * 1024;
static const int MAX_REPORT = 150;           // problems listed in the report

static WebServer* g_srv = nullptr;
static uint32_t g_restart_at = 0;            // millis() to restart at; 0 = none

// ── JSON in PSRAM ─────────────────────────────────────────────────────────
struct PsramJsonAllocator : ArduinoJson::Allocator {
    void* allocate(size_t n) override { return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
    void deallocate(void* p) override { heap_caps_free(p); }
    void* reallocate(void* p, size_t n) override { return heap_caps_realloc(p, n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
};
static PsramJsonAllocator g_alloc;

// ── Names ─────────────────────────────────────────────────────────────────
static const char* const TYPE_NAMES[DISPLAY_TYPE_COUNT] = {
    "Gauge", "Single Value", "Dual Value", "Quad Value", "Gauge + Value", "Graph",
    "Compass", "Position", "AIS", "Attitude", "Anchor Alarm", "Wind",
    "Hex Value", "Octo Value", "None", "Navigation", "Dial Gauge", "Dual Dial Gauge"};
static const char* const N0183_NAMES[3] = {"off", "rs485", "demo"};
static const char* const IMU_NAMES[3] = {"none", "icm20948", "demo"};
static const char* const AXIS_NAMES[6] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};
static const char* const GRID_NAMES[3] = {"off", "fixed", "moving"};
static const char* const STAT_NAMES[NAV_STAT_COUNT] = {"none", "average", "median", "minimum", "maximum", "range", "sd"};
static const char* const NAV_FIELD_NAMES[NAV_FIELD_COUNT] = {
    "left_tape", "right_tape", "heading_tape", "left_top", "left_bottom", "right_top", "right_bottom",
    "corner_top_left", "corner_top_right", "corner_bottom_left", "corner_bottom_right"};

static int name_index(const char* const* names, int n, const char* s) {
    if (!s) return -1;
    for (int i = 0; i < n; i++) if (strcasecmp(names[i], s) == 0) return i;
    return -1;
}

// ══════════════════════════════════════════════════════════════════════════
//  Export
// ══════════════════════════════════════════════════════════════════════════

// Value-slot decimals as shown in the file: -1 = automatic, else 0-4
static int slot_decimals(const ScreenConfig& c, int slot) {
    uint8_t raw = slot < VALUE_SLOTS_BASE ? c.value_decimals[slot] : c.value_decimals_ext[slot - VALUE_SLOTS_BASE];
    return raw == 0 ? -1 : raw - 1;
}

static void dial_out(JsonObject o, const DialConfig& d) {
    o["set_up"] = d.magic == DIAL_MAGIC;            // false: the defaults are used
    o["min"] = d.min;
    o["max"] = d.max;
    o["angle_min"] = d.ang_min;
    o["angle_max"] = d.ang_max;
    if (d.ang_zero == DIAL_ANGLE_AUTO) o["angle_zero"] = nullptr;   // null = even scale
    else o["angle_zero"] = d.ang_zero;
    o["major_step"] = d.major;
    o["minor_ticks"] = d.minor;
    o["scale_decimals"] = d.scale_dp;
    o["show_value"] = (d.opts & DIAL_OPT_VALUE) != 0;
    o["show_unit"] = (d.opts & DIAL_OPT_UNIT) != 0;
    o["show_peak_markers"] = (d.opts & DIAL_OPT_PEAK_MARKS) != 0;
    o["show_peak_values"] = (d.opts & DIAL_OPT_PEAK_TEXT) != 0;
    o["value_sector_color"] = (d.opts & DIAL_OPT_SECTOR_COL) != 0;
    o["show_numbers"] = (d.opts & DIAL_OPT_NUMBERS) != 0;
    o["show_label"] = (d.opts & DIAL_OPT_LABEL) != 0;
    o["value_size"] = d.value_size;
    o["hub_size"] = d.hub_size;
    o["smoothing"] = d.smoothing;
    o["face_opacity"] = d.face_opa;
    o["background_color"] = d.bg_color;
    o["face_color"] = d.face_color;
    o["rim_color"] = d.bezel_color;
    o["band_color"] = d.track_color;
    o["tick_color"] = d.tick_color;
    o["needle_color"] = d.needle_color;
    o["value_color"] = d.value_color;
    o["hub_color"] = d.hub_color;
    JsonArray secs = o["sectors"].to<JsonArray>();
    for (int k = 0; k < DIAL_SECTORS; k++) {
        JsonObject q = secs.add<JsonObject>();
        q["on"] = (d.sector_on & (1 << k)) != 0;
        q["from"] = d.sector[k].from;
        q["to"] = d.sector[k].to;
        q["color"] = d.sector[k].color;
        q["buzzer"] = (d.sector_buz & (1 << k)) != 0;
    }
}

static void screen_out(JsonObject o, int s) {
    ScreenConfig& c = screen_configs[s];
    o["screen"] = s + 1;
    o["display_type"] = c.display_type;
    o["display_type_name"] = c.display_type < DISPLAY_TYPE_COUNT ? TYPE_NAMES[c.display_type] : "Unknown";

    JsonArray labels = o["labels"].to<JsonArray>();
    for (int k = 0; k < LABEL_SLOTS; k++) labels.add(g_custom_labels[s * LABEL_SLOTS + k]);
    JsonArray dec = o["decimals"].to<JsonArray>();
    for (int k = 0; k < VALUE_SLOTS; k++) dec.add(slot_decimals(c, k));

    // Gauge (image) screens
    JsonObject g = o["gauge"].to<JsonObject>();
    g["background"] = c.background_path;
    g["show_bottom"] = c.show_bottom != 0;
    JsonArray gp = g["paths"].to<JsonArray>();
    for (int k = 0; k < 2; k++) gp.add(signalk_paths[s * 2 + k]);
    JsonArray icons = g["icons"].to<JsonArray>();
    for (int k = 0; k < 2; k++) {
        JsonObject ic = icons.add<JsonObject>();
        ic["path"] = c.icon_paths[k];
        ic["position"] = c.icon_pos[k];
    }
    JsonArray cal = g["calibration"].to<JsonArray>();
    for (int k = 0; k < 2; k++) {
        JsonArray pts = cal.add<JsonArray>();
        for (int p = 0; p < 5; p++) {
            JsonObject pt = pts.add<JsonObject>();
            pt["angle"] = gauge_cal[s][k][p].angle;
            pt["value"] = gauge_cal[s][k][p].value;
        }
    }
    JsonArray zones = g["zones"].to<JsonArray>();
    for (int k = 0; k < 2; k++) {
        JsonArray zs = zones.add<JsonArray>();
        for (int z = 0; z < 5; z++) {
            JsonObject zo = zs.add<JsonObject>();
            zo["min"] = c.min[k][z];
            zo["max"] = c.max[k][z];
            zo["color"] = c.color[k][z];
            zo["transparent"] = c.transparent[k][z];
            zo["buzzer"] = c.buzzer[k][z] != 0;
        }
    }
    JsonArray needles = g["needles"].to<JsonArray>();
    for (int k = 0; k < 2; k++) {
        NeedleStyle ns = get_needle_style(s, k);
        JsonObject n = needles.add<JsonObject>();
        n["color"] = ns.color;
        n["width"] = ns.width;
        n["inner"] = ns.inner;
        n["outer"] = ns.outer;
        n["center_x"] = ns.cx;
        n["center_y"] = ns.cy;
        n["rounded"] = ns.rounded;
        n["gradient"] = ns.gradient;
        n["foreground"] = ns.foreground;
    }

    // Single, Dual, Quad, Gauge + Value, Graph, Position (shared fields)
    JsonObject nu = o["number"].to<JsonObject>();
    nu["path"] = c.number_path;
    nu["font_size"] = c.number_font_size;
    nu["font_color"] = c.number_font_color;
    nu["background_color"] = c.number_bg_color;
    JsonObject du = o["dual"].to<JsonObject>();
    du["top_path"] = c.dual_top_path;
    du["top_font_size"] = c.dual_top_font_size;
    du["top_font_color"] = c.dual_top_font_color;
    du["bottom_path"] = c.dual_bottom_path;
    du["bottom_font_size"] = c.dual_bottom_font_size;
    du["bottom_font_color"] = c.dual_bottom_font_color;
    // Quad / Hex / Octo: value slots 1-8
    JsonArray mv = o["values"].to<JsonArray>();
    for (int k = 0; k < MULTI_MAX_SLOTS; k++) {
        JsonObject v = mv.add<JsonObject>();
        v["path"] = multi_slot_path(&c, k);
        v["font_size"] = *multi_slot_font_size(&c, k);
        v["font_color"] = multi_slot_font_color(&c, k);
        if (k >= 4) {                                   // slots 1-4 keep their alarms in the zones
            v["low_alarm"] = c.multi_low[k - 4];
            v["high_alarm"] = c.multi_high[k - 4];
            v["low_buzzer"] = c.multi_low_buz[k - 4] != 0;
            v["high_buzzer"] = c.multi_high_buz[k - 4] != 0;
        }
    }
    JsonObject gn = o["gauge_value"].to<JsonObject>();
    gn["center_path"] = c.gauge_num_center_path;
    gn["center_font_size"] = c.gauge_num_center_font_size;
    gn["center_font_color"] = c.gauge_num_center_font_color;
    JsonObject gr = o["graph"].to<JsonObject>();
    gr["chart_type"] = c.graph_chart_type;
    gr["time_range"] = c.graph_time_range;
    gr["path_2"] = c.graph_path_2;
    gr["color_2"] = c.graph_color_2;
    JsonObject po = o["position"].to<JsonObject>();
    po["latlon_color"] = c.pos_latlon_color;
    po["time_color"] = c.pos_time_color;
    po["divider_color"] = c.pos_divider_color;
    JsonArray src = o["sources"].to<JsonArray>();
    for (int k = 0; k < SRC_SLOTS; k++) src.add(c.src_path[k]);

    // Navigation
    JsonObject nv = o["navigation"].to<JsonObject>();
    JsonArray nf = nv["fields"].to<JsonArray>();
    for (int k = 0; k < NAV_FIELD_COUNT; k++) {
        JsonObject f = nf.add<JsonObject>();
        f["field"] = NAV_FIELD_NAMES[k];
        f["path"] = nav_field_path(&c, k);
        f["color"] = nav_field_color(&c, k);
        f["plus_sign"] = nav_field_plus_sign(&c, k) != 0;
        if (k >= NAV_ADI_TL) f["size"] = c.nav_corner_size[k - NAV_ADI_TL];
    }
    JsonArray att = nv["attitude_paths"].to<JsonArray>();
    for (int k = 0; k < 2; k++) att.add(c.nav_att_path[k]);
    JsonArray tapes = nv["tapes"].to<JsonArray>();
    for (int k = 0; k < 2; k++) {
        JsonObject t = tapes.add<JsonObject>();
        t["range"] = c.nav_range[k];
        t["graph"] = c.nav_graph_on[k] != 0;
        t["graph_time_range"] = c.nav_graph_range[k];
        t["graph_color"] = c.nav_graph_color[k];
        t["centre_line"] = (c.nav_graph_opts[k] & NAV_GRAPH_CENTRE_LINE) != 0;
        t["current_line"] = (c.nav_graph_opts[k] & NAV_GRAPH_CURRENT_LINE) != 0;
        t["stat"] = STAT_NAMES[nav_graph_stat(c.nav_graph_opts[k])];
    }
    nv["ground_grid"] = GRID_NAMES[(c.nav_grid & NAV_GRID_ON) ? ((c.nav_grid & NAV_GRID_MOVE) ? 2 : 1) : 0];
    nv["grid_spread"] = nav_grid_spread_pct(&c);
    nv["grid_tile_size"] = nav_grid_tile_pct(&c);

    // Dials
    JsonObject d1 = o["dial"].to<JsonObject>();
    dial_out(d1, c.dial);
    JsonObject d2 = o["dial_2"].to<JsonObject>();
    d2["path"] = c.dial2_path;
    dial_out(d2, c.dial2);
}

static void build_export(JsonDocument& doc, bool with_password) {
    doc["file"] = FILE_KIND;
    doc["version"] = FILE_VERSION;
    doc["board"] = BOARD;
    doc["firmware"] = FW_VERSION;

    JsonObject dev = doc["device"].to<JsonObject>();
    dev["brightness_percent"] = LCD_Backlight;
    {
        Preferences p;
        uint8_t lv = 0;
        if (p.begin("settings", true)) { lv = p.getUChar("brightness_lv", 0); p.end(); }
        dev["brightness_level"] = lv > 3 ? 0 : lv;     // 0 Normal, 1 Dim, 2 Night, 3 Night+
    }
    dev["auto_scroll_s"] = auto_scroll_sec;
    dev["no_data_after_s"] = data_timeout_sec;        // 0 = never
    dev["screen_off_min"] = screen_off_timeout_min;
    dev["rotate_180"] = display_rotate_180;
    dev["unit_system"] = (int)unit_system;
    dev["own_mmsi"] = saved_own_mmsi;

    JsonObject net = doc["network"].to<JsonObject>();
    net["ssid"] = saved_ssid;
    if (with_password) net["password"] = saved_password;
    net["hostname"] = saved_hostname;
    net["wifi_wait_s"] = wifi_wait_sec;
    net["signalk_host"] = saved_signalk_ip;
    net["signalk_port"] = saved_signalk_port;

    {
        N2kGwSettings gw;
        n2k_gw_load(gw);
        JsonObject n2k = doc["nmea2000"].to<JsonObject>();
        n2k["source"] = gw.off ? "off" : gw.demo ? "demo" : gw.use_wifi ? "wifi" : "can";
        n2k["gateway_format"] = gw.format;
        n2k["gateway_protocol"] = gw.udp ? "udp" : "tcp";
        n2k["gateway_host"] = gw.host;
        n2k["gateway_port"] = gw.port;
    }
    {
        Nmea0183Settings ns;
        nmea0183_load(ns);
        JsonObject n0 = doc["nmea0183"].to<JsonObject>();
        n0["port"] = N0183_NAMES[ns.port < 3 ? ns.port : 0];
        n0["baud"] = ns.baud;
        n0["auto_reconnect"] = ns.auto_reconnect;
        n0["sensor_port"] = ns.sensor_on;
        n0["sensor_baud"] = ns.sensor_baud;
        const StwCurve c = stw_cal_saved();
        JsonObject wc = n0["water_speed_calibration"].to<JsonObject>();
        wc["on"] = c.on;
        JsonArray pts = wc["points"].to<JsonArray>();
        for (int i = 0; i < c.n; i++) {
            JsonObject p = pts.add<JsonObject>();
            p["sensor_kn"] = roundf(c.p[i].raw / STW_KN * 100) / 100;
            p["actual_kn"] = roundf(c.p[i].real / STW_KN * 100) / 100;
        }
    }
    {
        Preferences p;
        uint8_t src = 0, fwd = 0, up = 4;
        if (p.begin("imu", true)) {
            src = p.getUChar("src", 0); fwd = p.getUChar("fwd", 0); up = p.getUChar("up", 4);
            p.end();
        }
        JsonObject imu = doc["i2c_sensor"].to<JsonObject>();
        imu["source"] = IMU_NAMES[src < 3 ? src : 0];
        imu["forward_axis"] = AXIS_NAMES[fwd < 6 ? fwd : 0];
        imu["up_axis"] = AXIS_NAMES[up < 6 ? up : 4];
    }

    JsonArray screens = doc["screens"].to<JsonArray>();
    for (int s = 0; s < NUM_SCREENS; s++) {
        screen_out(screens.add<JsonObject>(), s);
        esp_task_wdt_reset();
    }
}

static void handle_export() {
    const bool pw = g_srv->hasArg("password") && g_srv->arg("password") == "1";
    JsonDocument doc(&g_alloc);
    build_export(doc, pw);
    if (doc.overflowed()) {
        g_srv->send(500, "text/plain", "Not enough memory to build the file");
        return;
    }
    const size_t n = measureJsonPretty(doc);
    char* buf = (char*)heap_caps_malloc(n + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) { g_srv->send(500, "text/plain", "Not enough memory to send the file"); return; }
    serializeJsonPretty(doc, buf, n + 1);
    String fname = saved_hostname.length() ? saved_hostname : String("marine-display");
    for (size_t i = 0; i < fname.length(); i++)
        if (!isalnum((unsigned char)fname[i]) && fname[i] != '-' && fname[i] != '_') fname.setCharAt(i, '-');
    g_srv->sendHeader("Content-Disposition", "attachment; filename=\"" + fname + "-config.json\"");
    g_srv->sendHeader("Cache-Control", "no-store");
    g_srv->setContentLength(n);
    g_srv->send(200, "application/json", "");
    for (size_t i = 0; i < n; i += 4096) {
        g_srv->sendContent(buf + i, n - i < 4096 ? n - i : 4096);
        esp_task_wdt_reset();
    }
    heap_caps_free(buf);
    Serial.printf("[BACKUP] Exported the configuration (%u bytes%s)\n", (unsigned)n, pw ? ", with the WiFi password" : "");
}

// ══════════════════════════════════════════════════════════════════════════
//  Import: reading with checks
// ══════════════════════════════════════════════════════════════════════════

// What a load reads into: copies of the current settings, changed as the file
// is read, and only written to storage once it's all been checked
struct Staging {
    ScreenConfig screens[NUM_SCREENS];
    GaugeCalibrationPoint cal[NUM_SCREENS][2][5];
    String labels[NUM_SCREENS * LABEL_SLOTS];
    String gauge_paths[NUM_SCREENS * 2];
    NeedleStyle needles[NUM_SCREENS][2];
    // device
    uint16_t auto_scroll, screen_off, data_timeout;
    uint8_t brightness, brightness_level, unit_system;
    bool rotate;
    String own_mmsi;
    // network
    String ssid, password, hostname, signalk_host;
    uint16_t wifi_wait, signalk_port;
    bool password_given;
    // sources
    N2kGwSettings n2k;
    Nmea0183Settings n0183;
    StwCurve stw;
    uint8_t imu_src, imu_fwd, imu_up;
};

struct Reader {
    std::vector<String> problems;   // "where: what's wrong"
    std::vector<String> notes;      // things worth knowing (not wrong)
    int read = 0;                   // values read and accepted
    void bad(const String& where, const String& what) {
        if ((int)problems.size() < MAX_REPORT) problems.push_back(where + ": " + what);
        else if ((int)problems.size() == MAX_REPORT) problems.push_back("... more problems not listed");
    }
};

static String shown(JsonVariantConst v) {
    String s;
    serializeJson(v, s);
    if (s.length() > 48) s = s.substring(0, 45) + "...";
    return s;
}

static bool is_whole(JsonVariantConst v, long* out) {
    if (v.is<long>()) { *out = v.as<long>(); return true; }
    if (v.is<double>()) {
        double d = v.as<double>();
        if (isfinite(d) && floor(d) == d && fabs(d) < 2e9) { *out = (long)d; return true; }
    }
    return false;
}

// A whole number lo..hi. Missing: false, nothing changed.
template <typename T>
static bool rd_int(Reader& r, JsonObjectConst o, const char* key, const String& where, T& out, long lo, long hi) {
    JsonVariantConst v = o[key];
    if (v.isNull()) return false;
    long x;
    if (!is_whole(v, &x)) { r.bad(where + "." + key, "must be a whole number from " + String(lo) + " to " + String(hi) + " (got " + shown(v) + ")"); return false; }
    if (x < lo || x > hi) { r.bad(where + "." + key, "must be from " + String(lo) + " to " + String(hi) + " (got " + String(x) + ")"); return false; }
    out = (T)x;
    r.read++;
    return true;
}

static bool rd_float(Reader& r, JsonObjectConst o, const char* key, const String& where, float& out, float lo, float hi) {
    JsonVariantConst v = o[key];
    if (v.isNull()) return false;
    if (!v.is<double>()) { r.bad(where + "." + key, "must be a number (got " + shown(v) + ")"); return false; }
    double d = v.as<double>();
    if (!isfinite(d) || d < lo || d > hi) {
        r.bad(where + "." + key, "must be a number from " + String(lo, 0) + " to " + String(hi, 0) + " (got " + shown(v) + ")");
        return false;
    }
    out = (float)d;
    r.read++;
    return true;
}

static bool rd_bool(Reader& r, JsonObjectConst o, const char* key, const String& where, bool& out) {
    JsonVariantConst v = o[key];
    if (v.isNull()) return false;
    if (v.is<bool>()) out = v.as<bool>();
    else {
        long x;
        if (!is_whole(v, &x) || (x != 0 && x != 1)) { r.bad(where + "." + key, "must be true or false (got " + shown(v) + ")"); return false; }
        out = x != 0;
    }
    r.read++;
    return true;
}

enum StrKind {
    S_PATH,      // data path, file path, host: printable ASCII, no spaces at the ends
    S_TEXT,      // free text (labels, SSID): any UTF-8, no control characters
    S_COLOR,     // "#RRGGBB"
    S_COLOR_OPT, // "#RRGGBB" or "" (default)
};

static bool str_ok(const char* s, StrKind k, String& why) {
    const size_t n = strlen(s);
    if (k == S_COLOR || k == S_COLOR_OPT) {
        if (k == S_COLOR_OPT && n == 0) return true;
        bool ok = n == 7 && s[0] == '#';
        for (int i = 1; ok && i < 7; i++) ok = isxdigit((unsigned char)s[i]);
        if (!ok) why = "must be a colour like \"#FF8800\"";
        return ok;
    }
    for (size_t i = 0; i < n; i++) {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20 || c == 0x7F) { why = "contains a control character"; return false; }
        if (k == S_PATH && c > 0x7E) { why = "must be plain ASCII"; return false; }
    }
    return true;
}

// Text into a char[cap] (cap - 1 characters at most)
static bool rd_str(Reader& r, JsonObjectConst o, const char* key, const String& where, char* dst, size_t cap, StrKind k) {
    JsonVariantConst v = o[key];
    if (v.isNull()) return false;
    if (!v.is<const char*>()) { r.bad(where + "." + key, "must be text (got " + shown(v) + ")"); return false; }
    const char* s = v.as<const char*>();
    if (strlen(s) >= cap) { r.bad(where + "." + key, "is too long (" + String(strlen(s)) + " characters; at most " + String(cap - 1) + ")"); return false; }
    String why;
    if (!str_ok(s, k, why)) { r.bad(where + "." + key, why + " (got " + shown(v) + ")"); return false; }
    strncpy(dst, s, cap - 1);
    dst[cap - 1] = '\0';
    r.read++;
    return true;
}

// Text into a String (max_len characters at most)
static bool rd_string(Reader& r, JsonVariantConst v, const String& where, String& out, size_t max_len, StrKind k) {
    if (v.isNull()) return false;
    if (!v.is<const char*>()) { r.bad(where, "must be text (got " + shown(v) + ")"); return false; }
    const char* s = v.as<const char*>();
    if (strlen(s) > max_len) { r.bad(where, "is too long (" + String(strlen(s)) + " characters; at most " + String(max_len) + ")"); return false; }
    String why;
    if (!str_ok(s, k, why)) { r.bad(where, why + " (got " + shown(v) + ")"); return false; }
    out = s;
    r.read++;
    return true;
}

// One of the names (case doesn't matter)
static bool rd_name(Reader& r, JsonObjectConst o, const char* key, const String& where,
                    const char* const* names, int n, int& out) {
    JsonVariantConst v = o[key];
    if (v.isNull()) return false;
    int i = v.is<const char*>() ? name_index(names, n, v.as<const char*>()) : -1;
    if (i < 0) {
        String list;
        for (int k = 0; k < n; k++) { if (k) list += ", "; list += String("\"") + names[k] + "\""; }
        r.bad(where + "." + key, "must be one of " + list + " (got " + shown(v) + ")");
        return false;
    }
    out = i;
    r.read++;
    return true;
}

// A section: missing is fine (false), anything but an object is a problem
static bool section(Reader& r, JsonObjectConst o, const char* key, const String& where, JsonObjectConst& out) {
    JsonVariantConst v = o[key];
    if (v.isNull()) return false;
    if (!v.is<JsonObjectConst>()) { r.bad(where + "." + key, "must be a { } section"); return false; }
    out = v.as<JsonObjectConst>();
    return true;
}

static bool list(Reader& r, JsonObjectConst o, const char* key, const String& where, JsonArrayConst& out, size_t max_n) {
    JsonVariantConst v = o[key];
    if (v.isNull()) return false;
    if (!v.is<JsonArrayConst>()) { r.bad(where + "." + key, "must be a [ ] list"); return false; }
    out = v.as<JsonArrayConst>();
    if (out.size() > max_n)
        r.bad(where + "." + key, "has " + String(out.size()) + " entries; only the first " + String(max_n) + " are used");
    return true;
}

// rd_int / rd_float into a field of a packed struct (ScreenConfig, DialConfig,
// GaugeCalibrationPoint): read into a temporary, then assign
#define RD_I(r, o, key, where, field, lo, hi) \
    do { auto _t = (field); if (rd_int(r, o, key, where, _t, lo, hi)) (field) = _t; } while (0)
#define RD_F(r, o, key, where, field, lo, hi) \
    do { float _t = (field); if (rd_float(r, o, key, where, _t, lo, hi)) (field) = _t; } while (0)

static String at(const String& where, const char* key, int i) { return where + "." + key + "[" + String(i) + "]"; }

static const float BIG = 1e9f;                // limit for scale and alarm values

static void dial_in(Reader& r, JsonObjectConst o, const String& w, DialConfig& d) {
    DialConfig before = d;
    bool b;
    if (rd_bool(r, o, "set_up", w, b) && !b) {
        // Not set up in the file: blank, as a dial that was never set up (the
        // display and the settings page then use the defaults)
        memset(&d, 0, sizeof(d));
        return;
    }
    if (d.magic != DIAL_MAGIC) dial_config_defaults(&d);
    RD_F(r, o, "min", w, d.min, -BIG, BIG);
    RD_F(r, o, "max", w, d.max, -BIG, BIG);
    if (!(d.max > d.min)) {
        r.bad(w + ".min/max", "the maximum must be above the minimum (got " + String(d.min, 3) + " to " + String(d.max, 3) + "); kept " +
              String(before.min, 3) + " to " + String(before.max, 3));
        d.min = before.min; d.max = before.max;
        if (!(d.max > d.min)) { d.min = 0; d.max = 100; }
    }
    RD_I(r, o, "angle_min", w, d.ang_min, -360, 360);
    RD_I(r, o, "angle_max", w, d.ang_max, -360, 360);
    bool zero_null = false;
    for (JsonPairConst kv : o) if (strcmp(kv.key().c_str(), "angle_zero") == 0 && kv.value().isNull()) zero_null = true;
    if (o["angle_zero"].is<const char*>()) {
        const char* z = o["angle_zero"].as<const char*>();
        if (strcasecmp(z, "even") == 0 || strcasecmp(z, "auto") == 0 || !z[0]) { d.ang_zero = DIAL_ANGLE_AUTO; r.read++; }
        else r.bad(w + ".angle_zero", "must be an angle from -360 to 360, or null for an even scale (got \"" + String(z) + "\")");
    } else if (zero_null) {
        d.ang_zero = DIAL_ANGLE_AUTO;                    // null: an even scale
        r.read++;
    } else {
        RD_I(r, o, "angle_zero", w, d.ang_zero, -360, 360);
    }
    RD_F(r, o, "major_step", w, d.major, 0.0f, BIG);
    RD_I(r, o, "minor_ticks", w, d.minor, 0, 9);
    RD_I(r, o, "scale_decimals", w, d.scale_dp, -1, 4);
    struct { const char* key; uint8_t bit; } flags[] = {
        {"show_value", DIAL_OPT_VALUE}, {"show_unit", DIAL_OPT_UNIT}, {"show_peak_markers", DIAL_OPT_PEAK_MARKS},
        {"show_peak_values", DIAL_OPT_PEAK_TEXT}, {"value_sector_color", DIAL_OPT_SECTOR_COL},
        {"show_numbers", DIAL_OPT_NUMBERS}, {"show_label", DIAL_OPT_LABEL}};
    for (auto& f : flags)
        if (rd_bool(r, o, f.key, w, b)) d.opts = b ? (d.opts | f.bit) : (d.opts & ~f.bit);
    RD_I(r, o, "value_size", w, d.value_size, 0, 2);
    RD_I(r, o, "hub_size", w, d.hub_size, 0, 2);
    RD_I(r, o, "smoothing", w, d.smoothing, 0, 2);
    RD_I(r, o, "face_opacity", w, d.face_opa, 0, 100);
    rd_str(r, o, "background_color", w, d.bg_color, sizeof(d.bg_color), S_COLOR);
    rd_str(r, o, "face_color", w, d.face_color, sizeof(d.face_color), S_COLOR);
    rd_str(r, o, "rim_color", w, d.bezel_color, sizeof(d.bezel_color), S_COLOR);
    rd_str(r, o, "band_color", w, d.track_color, sizeof(d.track_color), S_COLOR);
    rd_str(r, o, "tick_color", w, d.tick_color, sizeof(d.tick_color), S_COLOR);
    rd_str(r, o, "needle_color", w, d.needle_color, sizeof(d.needle_color), S_COLOR);
    rd_str(r, o, "value_color", w, d.value_color, sizeof(d.value_color), S_COLOR);
    rd_str(r, o, "hub_color", w, d.hub_color, sizeof(d.hub_color), S_COLOR);
    JsonArrayConst secs;
    if (list(r, o, "sectors", w, secs, DIAL_SECTORS)) {
        for (int k = 0; k < (int)secs.size() && k < DIAL_SECTORS; k++) {
            const String ws = at(w, "sectors", k);
            if (!secs[k].is<JsonObjectConst>()) { r.bad(ws, "must be a { } section"); continue; }
            JsonObjectConst q = secs[k].as<JsonObjectConst>();
            if (rd_bool(r, q, "on", ws, b)) d.sector_on = b ? (d.sector_on | (1 << k)) : (d.sector_on & ~(1 << k));
            if (rd_bool(r, q, "buzzer", ws, b)) d.sector_buz = b ? (d.sector_buz | (1 << k)) : (d.sector_buz & ~(1 << k));
            RD_F(r, q, "from", ws, d.sector[k].from, -BIG, BIG);
            RD_F(r, q, "to", ws, d.sector[k].to, -BIG, BIG);
            rd_str(r, q, "color", ws, d.sector[k].color, sizeof(d.sector[k].color), S_COLOR);
        }
    }
    d.magic = DIAL_MAGIC;
}

static void screen_in(Reader& r, JsonObjectConst o, int s, Staging& st) {
    const String w = "screens[" + String(s + 1) + "]";
    ScreenConfig& c = st.screens[s];
    JsonObjectConst sec;
    JsonArrayConst arr;

    RD_I(r, o, "display_type", w, c.display_type, 0, DISPLAY_TYPE_COUNT - 1);

    if (list(r, o, "labels", w, arr, LABEL_SLOTS))
        for (int k = 0; k < (int)arr.size() && k < LABEL_SLOTS; k++)
            rd_string(r, arr[k], at(w, "labels", k), st.labels[s * LABEL_SLOTS + k], 127, S_TEXT);
    if (list(r, o, "decimals", w, arr, VALUE_SLOTS)) {
        for (int k = 0; k < (int)arr.size() && k < VALUE_SLOTS; k++) {
            long x;
            if (arr[k].isNull()) continue;
            if (!is_whole(arr[k], &x) || x < -1 || x > VALUE_DECIMALS_MAX) {
                r.bad(at(w, "decimals", k), "must be -1 (automatic) or 0 to " + String(VALUE_DECIMALS_MAX) + " (got " + shown(arr[k]) + ")");
                continue;
            }
            uint8_t raw = x < 0 ? 0 : (uint8_t)(x + 1);
            if (k < VALUE_SLOTS_BASE) c.value_decimals[k] = raw; else c.value_decimals_ext[k - VALUE_SLOTS_BASE] = raw;
            r.read++;
        }
    }

    if (section(r, o, "gauge", w, sec)) {
        const String wg = w + ".gauge";
        rd_str(r, sec, "background", wg, c.background_path, sizeof(c.background_path), S_PATH);
        bool b;
        if (rd_bool(r, sec, "show_bottom", wg, b)) c.show_bottom = b;
        if (list(r, sec, "paths", wg, arr, 2))
            for (int k = 0; k < (int)arr.size() && k < 2; k++)
                rd_string(r, arr[k], at(wg, "paths", k), st.gauge_paths[s * 2 + k], 127, S_PATH);
        if (list(r, sec, "icons", wg, arr, 2))
            for (int k = 0; k < (int)arr.size() && k < 2; k++) {
                const String wi = at(wg, "icons", k);
                if (!arr[k].is<JsonObjectConst>()) { r.bad(wi, "must be a { } section"); continue; }
                JsonObjectConst ic = arr[k].as<JsonObjectConst>();
                rd_str(r, ic, "path", wi, c.icon_paths[k], sizeof(c.icon_paths[k]), S_PATH);
                RD_I(r, ic, "position", wi, c.icon_pos[k], 0, 3);
            }
        if (list(r, sec, "calibration", wg, arr, 2))
            for (int k = 0; k < (int)arr.size() && k < 2; k++) {
                const String wc = at(wg, "calibration", k);
                if (!arr[k].is<JsonArrayConst>()) { r.bad(wc, "must be a [ ] list of 5 points"); continue; }
                JsonArrayConst pts = arr[k].as<JsonArrayConst>();
                for (int p = 0; p < (int)pts.size() && p < 5; p++) {
                    const String wp = wc + "[" + String(p) + "]";
                    if (!pts[p].is<JsonObjectConst>()) { r.bad(wp, "must be a { } section"); continue; }
                    JsonObjectConst pt = pts[p].as<JsonObjectConst>();
                    RD_I(r, pt, "angle", wp, st.cal[s][k][p].angle, -360, 720);
                    RD_F(r, pt, "value", wp, st.cal[s][k][p].value, -BIG, BIG);
                }
            }
        if (list(r, sec, "zones", wg, arr, 2))
            for (int k = 0; k < (int)arr.size() && k < 2; k++) {
                const String wz = at(wg, "zones", k);
                if (!arr[k].is<JsonArrayConst>()) { r.bad(wz, "must be a [ ] list of 5 zones"); continue; }
                JsonArrayConst zs = arr[k].as<JsonArrayConst>();
                for (int z = 0; z < (int)zs.size() && z < 5; z++) {
                    const String wzz = wz + "[" + String(z) + "]";
                    if (!zs[z].is<JsonObjectConst>()) { r.bad(wzz, "must be a { } section"); continue; }
                    JsonObjectConst zo = zs[z].as<JsonObjectConst>();
                    RD_F(r, zo, "min", wzz, c.min[k][z], -BIG, BIG);
                    RD_F(r, zo, "max", wzz, c.max[k][z], -BIG, BIG);
                    rd_str(r, zo, "color", wzz, c.color[k][z], sizeof(c.color[k][z]), S_COLOR_OPT);
                    RD_I(r, zo, "transparent", wzz, c.transparent[k][z], 0, 1);
                    if (rd_bool(r, zo, "buzzer", wzz, b)) c.buzzer[k][z] = b;
                }
            }
        if (list(r, sec, "needles", wg, arr, 2))
            for (int k = 0; k < (int)arr.size() && k < 2; k++) {
                const String wn = at(wg, "needles", k);
                if (!arr[k].is<JsonObjectConst>()) { r.bad(wn, "must be a { } section"); continue; }
                JsonObjectConst n = arr[k].as<JsonObjectConst>();
                NeedleStyle& ns = st.needles[s][k];
                char col[8];
                strncpy(col, ns.color.c_str(), 7); col[7] = '\0';
                if (rd_str(r, n, "color", wn, col, sizeof(col), S_COLOR)) ns.color = col;
                RD_I(r, n, "width", wn, ns.width, 1, 64);
                RD_I(r, n, "inner", wn, ns.inner, 0, 800);
                RD_I(r, n, "outer", wn, ns.outer, 0, 800);
                RD_I(r, n, "center_x", wn, ns.cx, 0, 1000);
                RD_I(r, n, "center_y", wn, ns.cy, 0, 1000);
                rd_bool(r, n, "rounded", wn, ns.rounded);
                rd_bool(r, n, "gradient", wn, ns.gradient);
                rd_bool(r, n, "foreground", wn, ns.foreground);
            }
    }

    if (section(r, o, "number", w, sec)) {
        const String wn = w + ".number";
        rd_str(r, sec, "path", wn, c.number_path, sizeof(c.number_path), S_PATH);
        RD_I(r, sec, "font_size", wn, c.number_font_size, 0, 4);
        rd_str(r, sec, "font_color", wn, c.number_font_color, sizeof(c.number_font_color), S_COLOR_OPT);
        rd_str(r, sec, "background_color", wn, c.number_bg_color, sizeof(c.number_bg_color), S_COLOR_OPT);
    }
    if (section(r, o, "dual", w, sec)) {
        const String wd = w + ".dual";
        rd_str(r, sec, "top_path", wd, c.dual_top_path, sizeof(c.dual_top_path), S_PATH);
        RD_I(r, sec, "top_font_size", wd, c.dual_top_font_size, 0, 4);
        rd_str(r, sec, "top_font_color", wd, c.dual_top_font_color, sizeof(c.dual_top_font_color), S_COLOR_OPT);
        rd_str(r, sec, "bottom_path", wd, c.dual_bottom_path, sizeof(c.dual_bottom_path), S_PATH);
        RD_I(r, sec, "bottom_font_size", wd, c.dual_bottom_font_size, 0, 4);
        rd_str(r, sec, "bottom_font_color", wd, c.dual_bottom_font_color, sizeof(c.dual_bottom_font_color), S_COLOR_OPT);
    }
    if (list(r, o, "values", w, arr, MULTI_MAX_SLOTS))
        for (int k = 0; k < (int)arr.size() && k < MULTI_MAX_SLOTS; k++) {
            const String wv = at(w, "values", k);
            if (!arr[k].is<JsonObjectConst>()) { r.bad(wv, "must be a { } section"); continue; }
            JsonObjectConst v = arr[k].as<JsonObjectConst>();
            rd_str(r, v, "path", wv, multi_slot_path(&c, k), 128, S_PATH);
            RD_I(r, v, "font_size", wv, *multi_slot_font_size(&c, k), 0, 4);
            rd_str(r, v, "font_color", wv, multi_slot_font_color(&c, k), 8, S_COLOR_OPT);
            if (k >= 4) {
                bool b;
                RD_F(r, v, "low_alarm", wv, c.multi_low[k - 4], -BIG, BIG);
                RD_F(r, v, "high_alarm", wv, c.multi_high[k - 4], -BIG, BIG);
                if (rd_bool(r, v, "low_buzzer", wv, b)) c.multi_low_buz[k - 4] = b;
                if (rd_bool(r, v, "high_buzzer", wv, b)) c.multi_high_buz[k - 4] = b;
            }
        }
    if (section(r, o, "gauge_value", w, sec)) {
        const String wg = w + ".gauge_value";
        rd_str(r, sec, "center_path", wg, c.gauge_num_center_path, sizeof(c.gauge_num_center_path), S_PATH);
        RD_I(r, sec, "center_font_size", wg, c.gauge_num_center_font_size, 0, 4);
        rd_str(r, sec, "center_font_color", wg, c.gauge_num_center_font_color, sizeof(c.gauge_num_center_font_color), S_COLOR_OPT);
    }
    if (section(r, o, "graph", w, sec)) {
        const String wg = w + ".graph";
        RD_I(r, sec, "chart_type", wg, c.graph_chart_type, 0, 2);
        RD_I(r, sec, "time_range", wg, c.graph_time_range, 0, 5);
        rd_str(r, sec, "path_2", wg, c.graph_path_2, sizeof(c.graph_path_2), S_PATH);
        rd_str(r, sec, "color_2", wg, c.graph_color_2, sizeof(c.graph_color_2), S_COLOR_OPT);
    }
    if (section(r, o, "position", w, sec)) {
        const String wp = w + ".position";
        rd_str(r, sec, "latlon_color", wp, c.pos_latlon_color, sizeof(c.pos_latlon_color), S_COLOR_OPT);
        rd_str(r, sec, "time_color", wp, c.pos_time_color, sizeof(c.pos_time_color), S_COLOR_OPT);
        rd_str(r, sec, "divider_color", wp, c.pos_divider_color, sizeof(c.pos_divider_color), S_COLOR_OPT);
    }
    if (list(r, o, "sources", w, arr, SRC_SLOTS))
        for (int k = 0; k < (int)arr.size() && k < SRC_SLOTS; k++) {
            String v;
            if (rd_string(r, arr[k], at(w, "sources", k), v, 127, S_PATH)) strncpy(c.src_path[k], v.c_str(), 128);
        }

    if (section(r, o, "navigation", w, sec)) {
        const String wn = w + ".navigation";
        if (list(r, sec, "fields", wn, arr, NAV_FIELD_COUNT))
            for (int k = 0; k < (int)arr.size() && k < NAV_FIELD_COUNT; k++) {
                const String wf = at(wn, "fields", k);
                if (!arr[k].is<JsonObjectConst>()) { r.bad(wf, "must be a { } section"); continue; }
                JsonObjectConst f = arr[k].as<JsonObjectConst>();
                rd_str(r, f, "path", wf, nav_field_path(&c, k), 128, S_PATH);
                rd_str(r, f, "color", wf, nav_field_color(&c, k), 8, S_COLOR_OPT);
                bool b;
                if (rd_bool(r, f, "plus_sign", wf, b)) nav_set_field_plus_sign(&c, k, b);
                if (k >= NAV_ADI_TL) rd_int(r, f, "size", wf, c.nav_corner_size[k - NAV_ADI_TL], 0, 2);
            }
        if (list(r, sec, "attitude_paths", wn, arr, 2))
            for (int k = 0; k < (int)arr.size() && k < 2; k++) {
                String v;
                if (rd_string(r, arr[k], at(wn, "attitude_paths", k), v, 127, S_PATH)) strncpy(c.nav_att_path[k], v.c_str(), 128);
            }
        if (list(r, sec, "tapes", wn, arr, 2))
            for (int k = 0; k < (int)arr.size() && k < 2; k++) {
                const String wt = at(wn, "tapes", k);
                if (!arr[k].is<JsonObjectConst>()) { r.bad(wt, "must be a { } section"); continue; }
                JsonObjectConst t = arr[k].as<JsonObjectConst>();
                bool b;
                int st_i;
                RD_F(r, t, "range", wt, c.nav_range[k], 0.0f, BIG);
                if (rd_bool(r, t, "graph", wt, b)) c.nav_graph_on[k] = b;
                RD_I(r, t, "graph_time_range", wt, c.nav_graph_range[k], 0, 5);
                rd_str(r, t, "graph_color", wt, c.nav_graph_color[k], sizeof(c.nav_graph_color[k]), S_COLOR_OPT);
                uint8_t opts = c.nav_graph_opts[k];
                if (rd_bool(r, t, "centre_line", wt, b)) opts = b ? (opts | NAV_GRAPH_CENTRE_LINE) : (opts & ~NAV_GRAPH_CENTRE_LINE);
                if (rd_bool(r, t, "current_line", wt, b)) opts = b ? (opts | NAV_GRAPH_CURRENT_LINE) : (opts & ~NAV_GRAPH_CURRENT_LINE);
                if (rd_name(r, t, "stat", wt, STAT_NAMES, NAV_STAT_COUNT, st_i))
                    opts = (uint8_t)((opts & ~NAV_GRAPH_STAT_MASK) | (st_i << NAV_GRAPH_STAT_SHIFT));
                c.nav_graph_opts[k] = opts;
            }
        int gi;
        if (rd_name(r, sec, "ground_grid", wn, GRID_NAMES, 3, gi))
            c.nav_grid = gi == 0 ? 0 : gi == 1 ? NAV_GRID_ON : (NAV_GRID_ON | NAV_GRID_MOVE);
        RD_I(r, sec, "grid_spread", wn, c.nav_grid_spread, 0, 100);
        RD_I(r, sec, "grid_tile_size", wn, c.nav_grid_tile, 25, 250);
    }

    if (section(r, o, "dial", w, sec)) dial_in(r, sec, w + ".dial", c.dial);
    if (section(r, o, "dial_2", w, sec)) {
        rd_str(r, sec, "path", w + ".dial_2", c.dial2_path, sizeof(c.dial2_path), S_PATH);
        dial_in(r, sec, w + ".dial_2", c.dial2);
    }
}

static void staging_from_current(Staging& st) {
    memcpy(st.screens, screen_configs, sizeof(ScreenConfig) * NUM_SCREENS);
    for (int s = 0; s < NUM_SCREENS; s++)
        for (int g = 0; g < 2; g++) {
            for (int p = 0; p < 5; p++) st.cal[s][g][p] = gauge_cal[s][g][p];
            st.needles[s][g] = get_needle_style(s, g);
            st.gauge_paths[s * 2 + g] = signalk_paths[s * 2 + g];
        }
    for (int i = 0; i < NUM_SCREENS * LABEL_SLOTS; i++) st.labels[i] = g_custom_labels[i];
    st.auto_scroll = auto_scroll_sec;
    st.data_timeout = data_timeout_sec;
    st.screen_off = screen_off_timeout_min;
    st.brightness = LCD_Backlight;
    {
        Preferences p;
        st.brightness_level = 0;
        if (p.begin("settings", true)) { st.brightness_level = p.getUChar("brightness_lv", 0); p.end(); }
        if (st.brightness_level > 3) st.brightness_level = 0;
    }
    st.unit_system = (uint8_t)unit_system;
    st.rotate = display_rotate_180;
    st.own_mmsi = saved_own_mmsi;
    st.ssid = saved_ssid;
    st.password = saved_password;
    st.password_given = false;
    st.hostname = saved_hostname;
    st.signalk_host = saved_signalk_ip;
    st.wifi_wait = wifi_wait_sec;
    st.signalk_port = saved_signalk_port;
    n2k_gw_load(st.n2k);
    nmea0183_load(st.n0183);
    st.stw = stw_cal_saved();
    {
        Preferences p;
        st.imu_src = 0; st.imu_fwd = 0; st.imu_up = 4;
        if (p.begin("imu", true)) {
            st.imu_src = p.getUChar("src", 0); st.imu_fwd = p.getUChar("fwd", 0); st.imu_up = p.getUChar("up", 4);
            p.end();
        }
    }
}

// Reads the whole file into the staging copy. False if the file is refused
// as a whole (*why says why); otherwise problems are in r.
static bool read_file(JsonDocument& doc, Staging& st, Reader& r, String* why) {
    if (!doc.is<JsonObject>()) { *why = "The file isn't a { } JSON object."; return false; }
    JsonObjectConst root = doc.as<JsonObjectConst>();
    const char* kind = root["file"] | "";
    if (strcmp(kind, FILE_KIND) != 0) {
        *why = String("This isn't a display configuration file (\"file\" should be \"") + FILE_KIND + "\").";
        return false;
    }
    long ver = 0;
    if (!is_whole(root["version"], &ver) || ver < 1) { *why = "The file has no valid \"version\"."; return false; }
    if (ver > FILE_VERSION) {
        *why = "The file is version " + String(ver) + ", made by newer firmware; this firmware reads version " +
               String(FILE_VERSION) + ". Update the firmware first.";
        return false;
    }
    const char* board = root["board"] | "";
    if (board[0] && strcmp(board, BOARD) != 0)
        r.notes.push_back(String("The file was made on a different display (") + board + "): settings that suit that screen may need changing.");
    const char* fw = root["firmware"] | "";
    if (fw[0] && strcmp(fw, FW_VERSION) != 0)
        r.notes.push_back(String("The file was made by firmware ") + fw + "; this display runs " + FW_VERSION + ".");
    static const char* const KNOWN[] = {"file", "version", "board", "firmware", "device", "network", "nmea2000",
                                        "nmea0183", "i2c_sensor", "screens"};
    for (JsonPairConst kv : root) {
        bool known = false;
        for (const char* k : KNOWN) if (strcmp(kv.key().c_str(), k) == 0) known = true;
        if (!known) r.notes.push_back(String("Ignored an unknown section \"") + kv.key().c_str() + "\".");
    }

    JsonObjectConst sec;
    // Device
    if (section(r, root, "device", "device", sec)) {
        const String w = "device";
        int i;
        RD_I(r, sec, "brightness_percent", w, st.brightness, 0, 100);
        RD_I(r, sec, "brightness_level", w, st.brightness_level, 0, 3);
        RD_I(r, sec, "auto_scroll_s", w, st.auto_scroll, 0, 3600);
        RD_I(r, sec, "no_data_after_s", w, st.data_timeout, 0, DATA_TIMEOUT_MAX_SEC);
        RD_I(r, sec, "screen_off_min", w, st.screen_off, 0, 1440);
        rd_bool(r, sec, "rotate_180", w, st.rotate);
        RD_I(r, sec, "unit_system", w, st.unit_system, 0, UNIT_SYSTEM_COUNT - 1);
        String mmsi;
        if (rd_string(r, sec["own_mmsi"], w + ".own_mmsi", mmsi, 9, S_PATH)) {
            bool ok = mmsi.length() == 0 || mmsi == "0" || mmsi.length() == 9;
            for (size_t k = 0; ok && k < mmsi.length(); k++) ok = isdigit((unsigned char)mmsi[k]);
            if (ok) st.own_mmsi = mmsi;
            else { r.read--; r.bad(w + ".own_mmsi", "must be 9 digits, or \"\" for none (got \"" + mmsi + "\")"); }
        }
    }
    // Network
    if (section(r, root, "network", "network", sec)) {
        const String w = "network";
        rd_string(r, sec["ssid"], w + ".ssid", st.ssid, 32, S_TEXT);
        String pw;
        if (rd_string(r, sec["password"], w + ".password", pw, 63, S_TEXT)) {
            if (pw.length() > 0 && pw.length() < 8) { r.read--; r.bad(w + ".password", "a WiFi password is 8 to 63 characters, or \"\" for an open network"); }
            else { st.password = pw; st.password_given = true; }
        }
        String host;
        if (rd_string(r, sec["hostname"], w + ".hostname", host, 32, S_PATH)) {
            bool ok = true;
            for (size_t k = 0; ok && k < host.length(); k++) ok = isalnum((unsigned char)host[k]) || host[k] == '-';
            if (ok && host.length() && (host[0] == '-' || host[host.length() - 1] == '-')) ok = false;
            if (ok) st.hostname = host;
            else { r.read--; r.bad(w + ".hostname", "may only have letters, digits and '-' (not at the ends) (got \"" + host + "\")"); }
        }
        RD_I(r, sec, "wifi_wait_s", w, st.wifi_wait, 15, 300);
        String sk;
        if (rd_string(r, sec["signalk_host"], w + ".signalk_host", sk, 64, S_PATH)) {
            if (sk.indexOf(' ') >= 0) { r.read--; r.bad(w + ".signalk_host", "can't contain spaces (got \"" + sk + "\")"); }
            else st.signalk_host = sk;
        }
        RD_I(r, sec, "signalk_port", w, st.signalk_port, 0, 65535);
    }
    // NMEA 2000
    if (section(r, root, "nmea2000", "nmea2000", sec)) {
        const String w = "nmea2000";
        static const char* const SRC[4] = {"off", "can", "wifi", "demo"};
        int i;
        if (rd_name(r, sec, "source", w, SRC, 4, i)) {
            st.n2k.off = i == 0; st.n2k.use_wifi = i == 2; st.n2k.demo = i == 3;
        }
        RD_I(r, sec, "gateway_format", w, st.n2k.format, N2KGW_FMT_YDRAW, N2KGW_FMT_SEASMART);
        static const char* const PROTO[2] = {"tcp", "udp"};
        if (rd_name(r, sec, "gateway_protocol", w, PROTO, 2, i)) st.n2k.udp = i == 1;
        String host;
        if (rd_string(r, sec["gateway_host"], w + ".gateway_host", host, 64, S_PATH)) {
            if (host.indexOf(' ') >= 0) { r.read--; r.bad(w + ".gateway_host", "can't contain spaces"); }
            else st.n2k.host = host;
        }
        RD_I(r, sec, "gateway_port", w, st.n2k.port, 0, 65535);
        if (st.n2k.use_wifi && !st.n2k.off && !st.n2k.demo &&
            (st.n2k.port == 0 || (!st.n2k.udp && st.n2k.host.length() == 0))) {
            r.bad(w + ".source", "\"wifi\" needs a gateway_port (and a gateway_host for TCP); the source is left as \"can\"");
            st.n2k.use_wifi = false;
        }
    }
    // NMEA 0183
    if (section(r, root, "nmea0183", "nmea0183", sec)) {
        const String w = "nmea0183";
        int i;
        if (rd_name(r, sec, "port", w, N0183_NAMES, 3, i)) st.n0183.port = (uint8_t)i;
        auto read_baud = [&](const char* key, uint32_t& dst) {
            uint32_t baud = dst;
            if (!rd_int(r, sec, key, w, baud, 1200, 921600)) return;
            if (nmea0183_valid_baud(baud)) dst = baud;
            else { r.read--; r.bad(w + "." + key, "isn't one of the speeds the port supports (e.g. 4800 or 38400) (got " + String(baud) + ")"); }
        };
        read_baud("baud", st.n0183.baud);
        rd_bool(r, sec, "auto_reconnect", w, st.n0183.auto_reconnect);
        rd_bool(r, sec, "sensor_port", w, st.n0183.sensor_on);
        read_baud("sensor_baud", st.n0183.sensor_baud);
        JsonObjectConst wc;
        if (section(r, sec, "water_speed_calibration", w, wc)) {
            const String wp = w + ".water_speed_calibration";
            StwCurve c = st.stw;
            rd_bool(r, wc, "on", wp, c.on);
            JsonArrayConst pts;
            if (list(r, wc, "points", wp, pts, STW_CAL_MAX_POINTS)) {
                c.n = 0;
                for (JsonVariantConst v : pts) {
                    if (c.n == STW_CAL_MAX_POINTS) break;
                    JsonObjectConst o = v.as<JsonObjectConst>();
                    const String wi = wp + ".points[" + String(c.n) + "]";
                    float a = NAN, t = NAN;                // a missing one fails the check below
                    rd_float(r, o, "sensor_kn", wi, a, 0.1f, 100);
                    rd_float(r, o, "actual_kn", wi, t, 0.1f, 100);
                    c.p[c.n++] = {a * STW_KN, t * STW_KN};
                }
            }
            stw_curve_sort(c.p, c.n);
            if (const char* why = stw_curve_problem(c.p, c.n)) r.bad(wp, String(why) + " The calibration was left as it is.");
            else st.stw = c;
        }
    }
    // I2C motion sensor
    if (section(r, root, "i2c_sensor", "i2c_sensor", sec)) {
        const String w = "i2c_sensor";
        int i, f = st.imu_fwd, u = st.imu_up;
        if (rd_name(r, sec, "source", w, IMU_NAMES, 3, i)) st.imu_src = (uint8_t)i;
        bool gf = rd_name(r, sec, "forward_axis", w, AXIS_NAMES, 6, f);
        bool gu = rd_name(r, sec, "up_axis", w, AXIS_NAMES, 6, u);
        if (gf || gu) {
            if (f / 2 == u / 2) r.bad(w + ".forward_axis/up_axis", "must be at right angles (e.g. \"+X\" and \"+Z\"); kept as they were");
            else { st.imu_fwd = (uint8_t)f; st.imu_up = (uint8_t)u; }
        }
    }
    // Screens
    JsonArrayConst scr;
    if (list(r, root, "screens", "file", scr, 64)) {
        bool seen[NUM_SCREENS] = {false};
        int idx = 0;
        for (JsonVariantConst v : scr) {
            const String w = "screens[" + String(idx) + "]";
            idx++;
            if (!v.is<JsonObjectConst>()) { r.bad(w, "must be a { } section"); continue; }
            JsonObjectConst so = v.as<JsonObjectConst>();
            long n = idx;                                  // "screen": 1-based; else its place in the list
            if (!so["screen"].isNull() && !is_whole(so["screen"], &n)) { r.bad(w + ".screen", "must be a screen number"); continue; }
            if (n < 1 || n > NUM_SCREENS) {
                r.notes.push_back("Ignored screen " + String(n) + ": this display has screens 1 to " + String(NUM_SCREENS) + ".");
                continue;
            }
            if (seen[n - 1]) { r.bad(w + ".screen", "screen " + String(n) + " is in the file twice; the second is ignored"); continue; }
            seen[n - 1] = true;
            screen_in(r, so, (int)n - 1, st);
            esp_task_wdt_reset();
        }
        for (int s = 0; s < NUM_SCREENS; s++)
            if (!seen[s]) r.notes.push_back("Screen " + String(s + 1) + " isn't in the file: left as it is.");
    }
    return true;
}

// ══════════════════════════════════════════════════════════════════════════
//  Import: saving
// ══════════════════════════════════════════════════════════════════════════

// Everything to storage (not to the running display: it restarts next)
static void save_staging(const Staging& st, std::vector<String>& notes) {
    // Screens: calibration into the copies, then SD (read first at start-up) and NVS
    static ScreenConfig* out = nullptr;
    if (!out) out = (ScreenConfig*)heap_caps_malloc(sizeof(ScreenConfig) * NUM_SCREENS, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!out) { notes.push_back("Not enough memory to save the screens."); return; }
    memcpy(out, st.screens, sizeof(ScreenConfig) * NUM_SCREENS);
    for (int s = 0; s < NUM_SCREENS; s++)
        for (int g = 0; g < 2; g++)
            for (int p = 0; p < 5; p++) out[s].cal[g][p] = st.cal[s][g][p];

    bool sd_ok = false;
    if (SD_MMC.cardType() != CARD_NONE) {
        if (!SD_MMC.exists("/config")) SD_MMC.mkdir("/config");
        File f = SD_MMC.open("/config/screens.bin.tmp", FILE_WRITE);
        if (f) {
            const size_t total = sizeof(ScreenConfig) * NUM_SCREENS;
            size_t wrote = f.write((const uint8_t*)out, total);
            f.close();
            if (wrote == total) {
                SD_MMC.remove("/config/screens.bin");
                sd_ok = SD_MMC.rename("/config/screens.bin.tmp", "/config/screens.bin");
            } else {
                SD_MMC.remove("/config/screens.bin.tmp");
            }
        }
        // Gauge paths and labels: the SD copies too
        File pf = SD_MMC.open("/config/signalk_paths.txt", FILE_WRITE);
        if (pf) { for (int i = 0; i < NUM_SCREENS * 2; i++) pf.println(st.gauge_paths[i]); pf.close(); }
        File lf = SD_MMC.open("/config/screen_labels12.txt", FILE_WRITE);
        if (lf) { for (int i = 0; i < NUM_SCREENS * LABEL_SLOTS; i++) lf.println(st.labels[i]); lf.close(); }
    }
    if (!sd_ok) notes.push_back("No SD card (or it couldn't be written): the screens were saved to the internal memory only.");

    nvs_handle_t h;
    if (nvs_open(PREF_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        int failed = 0;
        for (int s = 0; s < NUM_SCREENS; s++) {
            char key[24];
            snprintf(key, sizeof(key), "screen%d", s);
            if (nvs_set_blob(h, key, &out[s], sizeof(ScreenConfig)) != ESP_OK) failed++;
            esp_task_wdt_reset();
        }
        nvs_commit(h);
        nvs_close(h);
        if (failed && !sd_ok) notes.push_back("Some screens couldn't be saved to the internal memory either.");
    }

    // Labels (NVS: one key per screen, slots joined by \x1f)
    {
        Preferences p;
        if (p.begin("labels", false)) {
            for (int s = 0; s < NUM_SCREENS; s++) {
                String v;
                for (int k = 0; k < LABEL_SLOTS; k++) { if (k) v += '\x1f'; v += st.labels[s * LABEL_SLOTS + k]; }
                p.putString((String("s") + s).c_str(), v);
            }
            p.end();
        }
    }
    // Device, WiFi, Signal K and gauge paths
    {
        Preferences p;
        if (p.begin("settings", false)) {
            p.putUShort("brightness", st.brightness);
            p.putUChar("brightness_lv", st.brightness_level);
            p.putUShort("auto_scroll", st.auto_scroll);
            p.putUShort("data_timeout", st.data_timeout);
            p.putUShort("screen_off_tmout", st.screen_off);
            p.putBool("rotate_180", st.rotate);
            p.putUShort("unit_system", st.unit_system);
            p.putString("own_mmsi", st.own_mmsi);
            p.putString("ssid", st.ssid);
            if (st.password_given) p.putString("password", st.password);
            p.putString("hostname", st.hostname);
            p.putUShort("wifi_wait", st.wifi_wait);
            p.putString("signalk_ip", st.signalk_host);
            p.putUShort("signalk_port", st.signalk_port);
            for (int i = 0; i < NUM_SCREENS * 2; i++) p.putString((String("skpath_") + i).c_str(), st.gauge_paths[i]);
            p.end();
        }
    }
    // Needles
    for (int s = 0; s < NUM_SCREENS; s++)
        for (int g = 0; g < 2; g++) {
            const NeedleStyle& n = st.needles[s][g];
            save_needle_style_from_args(s, g, n.color, n.width, n.inner, n.outer, n.cx, n.cy, n.rounded, n.gradient, n.foreground);
        }
    // Sources
    n2k_gw_save(st.n2k);
    nmea0183_save(st.n0183);
    stw_cal_store(st.stw);
    {
        Preferences p;
        uint8_t fwd = 0, up = 4;
        if (p.begin("imu", false)) {
            fwd = p.getUChar("fwd", 0); up = p.getUChar("up", 4);
            p.putUChar("src", st.imu_src);
            p.putUChar("fwd", st.imu_fwd);
            p.putUChar("up", st.imu_up);
            p.end();
        }
        if (fwd != st.imu_fwd || up != st.imu_up) {
            imu_cal_clear_all();                           // made for the old mounting
            notes.push_back("The I2C sensor's mounting changed, so its calibration was cleared: calibrate it again.");
        }
    }
}

// ── Upload ────────────────────────────────────────────────────────────────
static char* g_up = nullptr;
static size_t g_up_len = 0;
static bool g_up_too_big = false;

static void handle_upload() {
    HTTPUpload& up = g_srv->upload();
    if (up.status == UPLOAD_FILE_START) {
        if (!g_up) g_up = (char*)heap_caps_malloc(MAX_UPLOAD + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        g_up_len = 0;
        g_up_too_big = false;
    } else if (up.status == UPLOAD_FILE_WRITE) {
        if (!g_up || g_up_len + up.currentSize > MAX_UPLOAD) { g_up_too_big = true; return; }
        memcpy(g_up + g_up_len, up.buf, up.currentSize);
        g_up_len += up.currentSize;
    }
}

static void reply(bool ok, const String& headline, const Reader& r, bool restarting) {
    JsonDocument out(&g_alloc);
    out["ok"] = ok;
    out["headline"] = headline;
    out["read"] = r.read;
    out["restarting"] = restarting;
    JsonArray p = out["problems"].to<JsonArray>();
    for (const String& s : r.problems) p.add(s);
    JsonArray n = out["notes"].to<JsonArray>();
    for (const String& s : r.notes) n.add(s);
    String body;
    serializeJson(out, body);
    g_srv->send(200, "application/json", body);
}

static void import_file(Reader& r);

static void handle_import() {
    Reader r;
    import_file(r);
    if (g_up) { heap_caps_free(g_up); g_up = nullptr; }      // 512 KB of PSRAM: only while needed
    g_up_len = 0;
}

static void import_file(Reader& r) {
    const bool load = g_srv->hasArg("mode") && g_srv->arg("mode") == "load";
    if (g_up_too_big || !g_up) {
        reply(false, "The file is too big (more than " + String(MAX_UPLOAD / 1024) + " KB) or there was no memory for it.", r, false);
        return;
    }
    if (g_up_len == 0) { reply(false, "No file was received.", r, false); return; }
    g_up[g_up_len] = '\0';

    JsonDocument doc(&g_alloc);
    DeserializationError e = deserializeJson(doc, g_up, g_up_len);
    if (e) {
        reply(false, String("The file isn't valid JSON (") + e.c_str() + "). Nothing was changed.", r, false);
        return;
    }
    static Staging* st = nullptr;
    if (!st) {
        void* mem = heap_caps_malloc(sizeof(Staging), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (mem) st = new (mem) Staging();
    }
    if (!st) { reply(false, "Not enough memory to check the file.", r, false); return; }
    staging_from_current(*st);
    String why;
    if (!read_file(doc, *st, r, &why)) { reply(false, why + " Nothing was changed.", r, false); return; }

    const int nprob = (int)r.problems.size();
    if (!load) {
        reply(true, nprob ? String(nprob) + " problem" + (nprob == 1 ? "" : "s") + " found; " + String(r.read) +
                                " settings are fine. Loading would leave the settings with problems as they are now."
                          : "The file is fine: " + String(r.read) + " settings checked.",
              r, false);
        return;
    }
    save_staging(*st, r.notes);
    Serial.printf("[BACKUP] Loaded a configuration: %d settings, %d problems; restarting\n", r.read, nprob);
    reply(true, "Loaded " + String(r.read) + " settings" +
                    (nprob ? "; " + String(nprob) + " with problems were left as they were" : String("")) +
                    ". The display is restarting to use them.",
          r, true);
    g_restart_at = millis() + 3000;
}

// ── The page ──────────────────────────────────────────────────────────────
static void handle_page() {
    String html = "<html><head><meta name='viewport' content='width=device-width,initial-scale=1'>";
    html += web_page_style();
    html += "<title>Backup</title><style>"
            "#rep{margin-top:14px;font-size:0.92em}#rep ul{margin:6px 0 0 18px;padding:0}"
            "#rep li{margin:2px 0}.bad{color:#c22}.note{color:#777}"
            "</style></head><body><div class='container'><div class='tab-content'>";
    html += "<h2>Backup</h2>";
    html += "<h3 style='margin-top:12px;'>Save the configuration</h3>"
            "<p style='color:#666;font-size:0.9em'>Downloads every setting as one JSON file (readable in any text editor): "
            "device, WiFi and Signal K, data sources, needles, and every screen with its labels. "
            "Calibrations (IMU, attitude level) and the anchor position aren't included.</p>"
            "<label><input type='checkbox' id='pw'> Include the WiFi password</label> "
            "<small style='color:#888'>(it is stored as plain text in the file)</small>"
            "<div style='margin-top:10px'><button class='tab-btn' style='padding:10px 18px' "
            "onclick=\"location.href='/config/export?password='+(document.getElementById('pw').checked?1:0)\">Save to a file</button></div>";
    html += "<h3 style='margin-top:26px;border-top:1px solid #e6e9f2;padding-top:16px;'>Load a configuration</h3>"
            "<p style='color:#666;font-size:0.9em'>Every value is checked first. <b>Check</b> only reports; <b>Load</b> saves the "
            "settings that pass and restarts the display (settings with problems stay as they are). "
            "A file without the WiFi password keeps the current one.</p>"
            "<input type='file' id='f' accept='.json,application/json'>"
            "<div style='margin-top:10px'><button class='tab-btn' style='padding:10px 18px' onclick=\"send('check')\">Check</button> "
            "<button class='tab-btn' style='padding:10px 18px' onclick=\"if(confirm('Load these settings and restart the display?'))send('load')\">Load</button></div>"
            "<div id='rep'></div>";
    html += "<p style='margin-top:24px'><a href='/'>Back</a></p></div></div>";
    html += "<script>"
            "function esc(s){return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;');}"
            "function send(mode){"
              "var f=document.getElementById('f').files[0],rep=document.getElementById('rep');"
              "if(!f){rep.innerHTML='<p class=bad>Choose a file first.</p>';return;}"
              "rep.innerHTML='<p>'+(mode==='load'?'Loading':'Checking')+'...</p>';"
              "var fd=new FormData();fd.append('file',f,f.name);"
              "fetch('/config/import?mode='+mode,{method:'POST',body:fd}).then(function(r){return r.json();}).then(function(d){"
                "var h='<p class='+(d.ok?'':'bad')+'><b>'+esc(d.headline)+'</b></p>';"
                "if(d.problems.length){h+='<p class=bad>Problems:</p><ul>';d.problems.forEach(function(p){h+='<li class=bad>'+esc(p)+'</li>';});h+='</ul>';}"
                "if(d.notes.length){h+='<p class=note>Notes:</p><ul>';d.notes.forEach(function(p){h+='<li class=note>'+esc(p)+'</li>';});h+='</ul>';}"
                "if(d.restarting)setTimeout(function(){location.href='/';},15000);"
                "rep.innerHTML=h;"
              "}).catch(function(){rep.innerHTML='<p class=bad>No reply from the display.</p>';});"
            "}"
            "</script></body></html>";
    g_srv->send(200, "text/html", html);
}

// ── Public ────────────────────────────────────────────────────────────────
void config_backup_register_routes(WebServer& server) {
    g_srv = &server;
    server.on("/backup", HTTP_GET, handle_page);
    server.on("/config/export", HTTP_GET, handle_export);
    server.on("/config/import", HTTP_POST, handle_import, handle_upload);
}

void config_backup_loop() {
    if (g_restart_at && (int32_t)(millis() - g_restart_at) >= 0) {
        Serial.println("[BACKUP] Restarting to use the loaded configuration");
        Serial.flush();
        ESP.restart();
    }
}
