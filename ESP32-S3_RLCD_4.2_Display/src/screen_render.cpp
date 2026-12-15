/*
 * Screen rendering engine for RLCD Marine Display.
 *
 * Creates LVGL widgets for each configured display type
 * (Number, Dual, Quad, Graph, Compass, Position) on the
 * monochrome 400×300 reflective LCD.
 *
 * Value labels are stored so update_screen_values() can refresh
 * them periodically with live data from the SignalK WebSocket.
 */

#include "screen_render.h"
#include "screen_config.h"
#include "signalk_config.h"
#include "local_time.h"
#include "fixed_text.h"
#include "unit_convert.h"
#include "value_format.h"
#include "rlcd_wind.h"
#include "LVGL_Driver.h"
#include <lvgl.h>
#include <Arduino.h>
#include <WiFi.h>
#include <esp_log.h>
#include <math.h>

#include "audio_alert.h"
#include <esp_heap_caps.h>

static const char *TAG = "screen_render";

static int current_screen = 0;

static void set_text_if_changed(lv_obj_t* lbl, const char* txt);

// ─── Stored label references for live value updates ─────────────────────────
// These get set during render_*() and read during update_screen_values().
// Only valid for the currently rendered screen.

// Each data slot: a header (label left, unit right, thin line under it) and
// the value centred in the space below, in the largest font up to the one
// chosen that fits.
struct DataSlot {
    lv_obj_t* container; // bounding container (for zone flash; NULL for unconstrained)
    lv_obj_t* desc;
    lv_obj_t* value;
    lv_obj_t* unit;
    lv_obj_t* rule;      // line under the header
    uint8_t   font_max;  // RlcdFontSize chosen on the Screens page
    int16_t   ax, ay, aw, ah;   // value area inside the container
};

static DataSlot slot_number = {};    // Number: single value

static DataSlot slot_dual_top = {};  // Dual: top value
static DataSlot slot_dual_bot = {};  // Dual: bottom value

static DataSlot slot_quad[4] = {};   // Quad: TL, TR, BL, BR

static lv_obj_t* val_compass_hdg = NULL; // Compass: heading
static lv_obj_t* val_compass_card = NULL; // Compass: cardinal direction
static DataSlot slot_compass_bl = {};    // Compass: bottom-left extra
static DataSlot slot_compass_br = {};    // Compass: bottom-right extra

// Linear tape compass geometry (400×300 monochrome)
// Horizontal tape strip across top; ticks and labels move left/right.
#define C_TAPE_Y         10    // top of tape band
#define C_TAPE_H         50    // tape band height
#define C_TAPE_BOT       (C_TAPE_Y + C_TAPE_H)  // 60
#define C_TICK_MAJ_H     30    // major tick (10°) height
#define C_TICK_MIN_H     15    // minor tick (5°) height
#define C_PPD             4    // pixels per degree
#define C_TICK_HALF      50    // ±50° visible
#define C_TICK_STEP       5
#define C_N_TICKS        21    // (50*2/5)+1
#define C_LBL_HALF       45
#define C_LBL_STEP       10
#define C_N_LABELS       10    // (45*2/10)+1 + safety

static lv_obj_t*   c_tick_lines[C_N_TICKS]  = {};
static lv_point_t  c_tick_pts[C_N_TICKS][2] = {};
static lv_obj_t*   c_deg_lbl[C_N_LABELS]    = {};
static lv_obj_t*   c_ptr_lines[2]           = {};
static lv_point_t  c_ptr_pts[2][2]          = {};

static FixedText val_pos_lat    = {};    // Position: latitude (fixed-width digits)
static FixedText val_pos_lon    = {};    // Position: longitude (fixed-width digits)
static FixedText val_pos_time   = {};    // Position: time, fixed-width digits, zone after it
static lv_obj_t* val_pos_zone   = NULL;  // "GMT", "UTC+5:30" (smaller font)
static char      pos_zone_txt[12] = {};

// Show the Position time and zone, changing only the cells whose text changed.
static void set_pos_time(const char* t, const char* zone) {
    fixed_text_set(val_pos_time, t);
    if (strcmp(pos_zone_txt, zone) != 0 && val_pos_zone) {
        lv_label_set_text(val_pos_zone, zone);
        snprintf(pos_zone_txt, sizeof(pos_zone_txt), "%s", zone);
    }
}
static lv_obj_t* val_pos_date   = NULL;  // Position: date

static lv_obj_t* graph_chart    = NULL;  // Graph: chart object
static lv_chart_series_t* graph_ser1 = NULL;
static lv_chart_series_t* graph_ser2 = NULL;
static lv_obj_t* graph_val2 = NULL;        // Graph: second reading (two-line header)
static lv_obj_t* graph_desc2 = NULL;
static lv_obj_t* graph_unit2 = NULL;
static DataSlot slot_graph = {};         // Graph: current value + desc + unit
static lv_obj_t* graph_y_min_lbl = NULL; // Graph: Y-axis min label
static lv_obj_t* graph_y_max_lbl = NULL; // Graph: Y-axis max label
static lv_obj_t* graph_y_mid_lbl = NULL; // Graph: Y-axis middle label

// Y range from the lowest/highest points (gaps skipped), with a little room
// above and below. Never below 0 when nothing is negative.
static void graph_apply_range(int32_t lo, int32_t hi, uint8_t scale) {
    if (!graph_chart) return;
    if (scale == 0) scale = 1;
    if (lo > hi) { lo = 0; hi = 0; }   // only gaps so far
    float margin = (float)(hi - lo) * 0.1f;
    if (margin < (float)scale) margin = (float)scale;   // at least 1 unit
    int32_t y_min = (int32_t)floorf((float)lo - margin);
    int32_t y_max = (int32_t)ceilf((float)hi + margin);
    if (lo >= 0 && y_min < 0) y_min = 0;
    lv_chart_set_range(graph_chart, LV_CHART_AXIS_PRIMARY_Y, y_min, y_max);
    char b[16];
    lv_obj_t* lbls[3] = {graph_y_min_lbl, graph_y_mid_lbl, graph_y_max_lbl};
    float vals[3] = {(float)y_min, (y_min + y_max) / 2.0f, (float)y_max};
    for (int i = 0; i < 3; i++) {
        if (!lbls[i]) continue;
        if (scale == 10) snprintf(b, sizeof(b), "%.1f", vals[i] / 10.0f);
        else             snprintf(b, sizeof(b), "%.0f", vals[i]);
        set_text_if_changed(lbls[i], b);
    }
}

// ── PSRAM-backed persistent graph data ──────────────────────────────
#define GRAPH_POINTS 60

typedef struct {
    int32_t  series1[GRAPH_POINTS];
    int32_t  series2[GRAPH_POINTS];   // second line (gaps when not set)
    uint16_t write_index;
    uint16_t count;
    uint8_t  scale;              // points are value x scale (10 keeps one decimal); 0 = not set yet
    unsigned long last_sample_time;
} GraphDataBuffer;

static GraphDataBuffer* graph_buffers[NUM_SCREENS] = {};

static const char* const graph_range_names[] = {"30 s", "1 min", "5 min", "10 min", "30 min"};

// Points are stored as whole numbers: x10 keeps one decimal (3.6 bar), but
// RPM, percentages and angles are whole already and can be too big for x10.
static uint8_t graph_scale_for_unit(const char* unit) {
    if (!unit || !unit[0]) return 10;
    if (strstr(unit, "RPM") || strstr(unit, "rpm") || strchr(unit, '%') || strstr(unit, "\xc2\xb0")) return 1;
    return 10;
}

// The buffer's scale, fixed by its first real point
static uint8_t graph_buffer_scale(GraphDataBuffer* b, const char* unit) {
    uint8_t sc = graph_scale_for_unit(unit);
    if (!b) return sc;
    if (b->scale == 0) b->scale = sc;
    return b->scale;
}

static int32_t graph_point(float v, uint8_t scale) {
    if (isnan(v)) return (int32_t)LV_CHART_POINT_NONE;   // no data: a gap
    float sv = v * (float)scale;
    if (sv > 32000.0f) sv = 32000.0f;      // keep clear of the gap marker
    if (sv < -32000.0f) sv = -32000.0f;
    return (int32_t)lroundf(sv);
}

static const unsigned long graph_sample_intervals[] = {
    500,    // 30s
    1000,   // 1m
    5000,   // 5m
    10000,  // 10m
    30000   // 30m
};

static void graph_ensure_buffer(int screen) {
    if (screen < 0 || screen >= NUM_SCREENS) return;
    if (graph_buffers[screen]) return;
    graph_buffers[screen] = (GraphDataBuffer*)heap_caps_calloc(
        1, sizeof(GraphDataBuffer), MALLOC_CAP_SPIRAM);
    if (graph_buffers[screen])
        ESP_LOGI(TAG, "PSRAM graph buffer allocated for screen %d", screen);
}

static void graph_buffer_push(int screen, int32_t value, int32_t value2) {
    GraphDataBuffer* buf = graph_buffers[screen];
    if (!buf) return;
    buf->series1[buf->write_index] = value;
    buf->series2[buf->write_index] = value2;
    buf->write_index = (buf->write_index + 1) % GRAPH_POINTS;
    if (buf->count < GRAPH_POINTS) buf->count++;
}

// Gauge
static lv_obj_t* gauge_meter     = NULL;  // Gauge: lv_meter (radial)
static lv_meter_indicator_t* gauge_needle = NULL;
static lv_obj_t* gauge_bar       = NULL;  // Gauge: lv_bar (bar style)
static lv_obj_t* gauge_val_lbl   = NULL;  // Gauge: value label
static lv_obj_t* gauge_unit_lbl  = NULL;  // Gauge: unit label
static lv_obj_t* gauge_desc_lbl  = NULL;  // Gauge: description label
static lv_obj_t* gauge_min_lbl   = NULL;  // Gauge: min range label
static lv_obj_t* gauge_max_lbl   = NULL;  // Gauge: max range label

// Remote alert icon (flashing warning triangle, top-right)
static lv_obj_t* remote_alert_icon = NULL;
static void create_alert_icon(lv_obj_t* scr);

static int8_t zone_flash_shown[6];   // flash state drawn per zone (-1 = not yet)
static int slot_rule_next;
static int compass_tape_deg = -1000;   // heading the tape was last drawn for

static void clear_label_refs() {
    slot_number = {};
    slot_dual_top = slot_dual_bot = {};
    for (int i = 0; i < 4; i++) slot_quad[i] = {};
    val_compass_hdg = NULL;
    val_compass_card = NULL;
    slot_compass_bl = slot_compass_br = {};
    for (int i = 0; i < C_N_TICKS; i++) c_tick_lines[i] = NULL;
    for (int i = 0; i < C_N_LABELS; i++) c_deg_lbl[i] = NULL;
    c_ptr_lines[0] = c_ptr_lines[1] = NULL;
    val_pos_lat = FixedText{};
    val_pos_lon = FixedText{};
    val_pos_time = FixedText{};
    val_pos_date = val_pos_zone = NULL;
    graph_chart = NULL;
    graph_ser1 = graph_ser2 = NULL;
    graph_val2 = graph_desc2 = graph_unit2 = NULL;
    slot_graph = {};
    graph_y_min_lbl = graph_y_max_lbl = graph_y_mid_lbl = NULL;
    slot_rule_next = 0;
    rlcd_wind_reset();
    compass_tape_deg = -1000;
    for (int i = 0; i < 6; i++) zone_flash_shown[i] = -1;
    gauge_meter = NULL;
    gauge_needle = NULL;
    gauge_bar = NULL;
    gauge_val_lbl = gauge_unit_lbl = gauge_desc_lbl = NULL;
    gauge_min_lbl = gauge_max_lbl = NULL;
    remote_alert_icon = NULL;
}

// ─── Font lookup ────────────────────────────────────────────────────────────

LV_FONT_DECLARE(inter_16);
LV_FONT_DECLARE(inter_24);
LV_FONT_DECLARE(inter_48);
LV_FONT_DECLARE(inter_72);
LV_FONT_DECLARE(inter_96);
LV_FONT_DECLARE(inter_120);
LV_FONT_DECLARE(inter_144);

// Value fonts (Inter SemiBold) and their pixel size, indexed by RlcdFontSize
struct ValueFont { const lv_font_t* font; uint8_t px; };
static const ValueFont value_fonts[] = {
    {&inter_48, 48}, {&inter_72, 72}, {&inter_96, 96}, {&inter_120, 120}, {&inter_144, 144},
};
#define N_VALUE_FONTS 5

// Height of Inter's digits and capitals, as a share of the font size
#define INTER_CAP 0.727f

// Change a label's text only when it differs (each change redraws that area)
static void set_text_if_changed(lv_obj_t* lbl, const char* txt) {
    if (!lbl || !txt) return;
    const char* cur = lv_label_get_text(lbl);
    if (cur && strcmp(cur, txt) == 0) return;
    lv_label_set_text(lbl, txt);
}

// Top-left y for a label so its digits are centred on cy
static int ink_centre_y(const lv_font_t* f, uint8_t px, int cy) {
    return cy - (int)f->line_height + (int)f->base_line + (int)(px * INTER_CAP / 2.0f);
}

// Put text in a label, in the largest value font (up to max_idx) that fits
// w x h, with its digits centred on (cx, cy) in the parent's coordinates.
static void place_value(lv_obj_t* lbl, const char* txt, uint8_t max_idx,
                        int cx, int cy, int w, int h) {
    if (!lbl || !txt) return;
    if (max_idx >= N_VALUE_FONTS) max_idx = 0;
    int idx = max_idx;
    lv_point_t sz;
    for (; idx > 0; idx--) {
        const ValueFont& vf = value_fonts[idx];
        lv_txt_get_size(&sz, txt, vf.font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        if (sz.x <= w && vf.px * INTER_CAP <= h) break;
    }
    const ValueFont& vf = value_fonts[idx];
    // Still too wide in the smallest font (long text): cut it short with ".."
    char cut[64];
    snprintf(cut, sizeof(cut), "%s", txt);
    lv_txt_get_size(&sz, cut, vf.font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    size_t n = strlen(cut);
    while (sz.x > w && n > 1) {
        do { n--; } while (n > 0 && (cut[n] & 0xC0) == 0x80);   // whole UTF-8 characters
        cut[n] = '\0';
        char t[64];
        snprintf(t, sizeof(t), "%s..", cut);
        lv_txt_get_size(&sz, t, vf.font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        if (sz.x <= w || n <= 1) { snprintf(cut, sizeof(cut), "%s", t); break; }
    }
    txt = cut;
    lv_txt_get_size(&sz, txt, vf.font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    if (lv_obj_get_style_text_font(lbl, 0) != vf.font)
        lv_obj_set_style_text_font(lbl, vf.font, 0);
    set_text_if_changed(lbl, txt);
    int x = cx - sz.x / 2;
    int y = ink_centre_y(vf.font, vf.px, cy);
    if (lv_obj_get_x(lbl) != x || lv_obj_get_y(lbl) != y) lv_obj_set_pos(lbl, x, y);
}

static lv_obj_t* make_label(lv_obj_t* parent, const lv_font_t* f, const char* txt) {
    lv_obj_t* l = lv_label_create(parent);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_color(l, lv_color_black(), 0);
    lv_obj_set_style_text_font(l, f, 0);
    return l;
}

static lv_obj_t* make_line(lv_obj_t* parent, lv_point_t* pts, int width) {
    lv_obj_t* l = lv_line_create(parent);
    lv_line_set_points(l, pts, 2);
    lv_obj_set_style_line_color(l, lv_color_black(), 0);
    lv_obj_set_style_line_width(l, width, 0);
    return l;
}

// Header row: label on the left, unit (or other text) on the right, thin
// line underneath. Returns the y just below the line.
static int make_header(lv_obj_t* parent, int x, int y, int w, const lv_font_t* f,
                       lv_obj_t** left, lv_obj_t** right, lv_obj_t** rule,
                       lv_point_t* rule_pts) {
    *left = make_label(parent, f, "");
    lv_obj_set_width(*left, w - 16 - (w >= 300 ? 120 : 50));
    lv_label_set_long_mode(*left, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(*left, x + 8, y + 4);
    *right = make_label(parent, f, "");
    lv_obj_align(*right, LV_ALIGN_TOP_RIGHT, -(400 - (x + w)) - 8, y + 4);
    int ly = y + 4 + f->line_height + 2;
    rule_pts[0] = {(lv_coord_t)(x + 6), (lv_coord_t)ly};
    rule_pts[1] = {(lv_coord_t)(x + w - 6), (lv_coord_t)ly};
    *rule = make_line(parent, rule_pts, 1);
    return ly + 1;
}

// Rule points for each slot (lv_line keeps a pointer to them)
static lv_point_t slot_rule_pts[8][2];

// Data slot in a fixed region: header across the top, value centred below.
static DataSlot make_bounded_slot(lv_obj_t* parent, uint8_t font_size,
                                  int cx, int cy, int cw, int ch) {
    DataSlot slot = {};
    lv_obj_t* cont = lv_obj_create(parent);
    slot.container = cont;
    lv_obj_set_size(cont, cw, ch);
    lv_obj_set_pos(cont, cx, cy);
    lv_obj_set_style_bg_opa(cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_color(cont, lv_color_white(), 0);
    lv_obj_set_style_border_width(cont, 0, 0);
    lv_obj_set_style_radius(cont, 0, 0);
    lv_obj_set_style_pad_all(cont, 0, 0);
    lv_obj_clear_flag(cont, LV_OBJ_FLAG_SCROLLABLE);

    const lv_font_t* hf = (cw >= 300) ? &inter_24 : &inter_16;
    lv_point_t* rp = slot_rule_pts[slot_rule_next++ % 8];
    // Header inside the container: container coordinates, full width
    slot.desc = make_label(cont, hf, "");
    lv_obj_set_width(slot.desc, cw - 16 - (cw >= 300 ? 120 : 50));
    lv_label_set_long_mode(slot.desc, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(slot.desc, 8, 4);
    slot.unit = make_label(cont, hf, "");
    lv_obj_align(slot.unit, LV_ALIGN_TOP_RIGHT, -8, 4);
    int ly = 4 + hf->line_height + 2;
    rp[0] = {6, (lv_coord_t)ly};
    rp[1] = {(lv_coord_t)(cw - 6), (lv_coord_t)ly};
    slot.rule = make_line(cont, rp, 1);

    slot.value = make_label(cont, value_fonts[0].font, "");
    slot.font_max = font_size;
    slot.ax = 4;
    slot.ay = ly + 4;
    slot.aw = cw - 8;
    slot.ah = ch - slot.ay - 4;
    place_value(slot.value, "--", slot.font_max,
                slot.ax + slot.aw / 2, slot.ay + slot.ah / 2, slot.aw, slot.ah);
    return slot;
}

// ─── Helper: format a reading for display ───────────────────────────────────

// Convert SI value and format as number only (no unit appended)
static void format_converted_value(char* buf, size_t len, float si_value,
                                    const char* path) {
    if (isnan(si_value)) {
        format_reading(buf, len, NAN, "");
        return;
    }
    String si_unit = get_sensor_unit_by_path(path);
    String display_unit;
    float converted = convert_unit(si_value, si_unit, String(path), display_unit);
    format_reading(buf, len, converted, display_unit.c_str());
}

// Get the display unit string for a path (e.g. "kn", "°C")
static String get_display_unit(const char* path) {
    String si_unit = get_sensor_unit_by_path(path);
    String display_unit;
    convert_unit(0.0f, si_unit, String(path), display_unit);
    return display_unit;
}

// Labels come from Signal K: the path's Display Name, else its Description.
static String get_slot_description(const char* path) {
    return get_sensor_description_by_path(path);
}

// Text to show instead of a number, as on the 4" Square: wind angles as
// "45° P", the time from navigation.datetime, or a text value ("motoring").
// desc is set when the label should differ from the path's name.
static bool slot_text(const char* path, String& text, String& desc) {
    desc = "";
    if (wind_angle_text(path, text)) return true;
    if (strcmp(path, "navigation.datetime") == 0) {
        static const char* const MON[12] = {"Jan","Feb","Mar","Apr","May","Jun",
                                            "Jul","Aug","Sep","Oct","Nov","Dec"};
        int y, mo, d, h, mi, sc;
        char zone[12];
        if (!no_data_since(g_sk_datetime_ms) && g_sk_datetime[0] &&
            local_time_from_utc(g_sk_datetime, y, mo, d, h, mi, sc, zone, sizeof(zone))) {
            char b[32];
            snprintf(b, sizeof(b), "%02d:%02d", h, mi);
            text = b;
            snprintf(b, sizeof(b), "%s  %d %s %d", zone, d, MON[(mo + 11) % 12], y);
            desc = b;
        } else {
            local_time_from_utc("2000-01-01T00:00:00", y, mo, d, h, mi, sc, zone, sizeof(zone));
            text = "--";
            desc = String("Time (") + zone + ")";
        }
        return true;
    }
    return get_sensor_text_by_path(path, text);
}

// Update a DataSlot with live values
static void update_data_slot(DataSlot& slot, const char* path) {
    char buf[64];
    String text, tdesc;
    if (slot.value && path && path[0] && slot_text(path, text, tdesc)) {
        place_value(slot.value, text.c_str(), slot.font_max,
                    slot.ax + slot.aw / 2, slot.ay + slot.ah / 2, slot.aw, slot.ah);
        if (slot.unit) set_text_if_changed(slot.unit, "");
        if (slot.desc) set_text_if_changed(slot.desc,
                           tdesc.length() ? tdesc.c_str() : get_slot_description(path).c_str());
        return;
    }
    if (slot.value && path && path[0]) {
        float v = get_sensor_value_by_path(path);
        format_converted_value(buf, sizeof(buf), v, path);
        place_value(slot.value, buf, slot.font_max,
                    slot.ax + slot.aw / 2, slot.ay + slot.ah / 2, slot.aw, slot.ah);
        if (slot.unit) set_text_if_changed(slot.unit, get_display_unit(path).c_str());
        if (slot.desc) set_text_if_changed(slot.desc, get_slot_description(path).c_str());
    }
}

// ─── Render: Number ─────────────────────────────────────────────────────────

static void render_number(lv_obj_t* scr, const RlcdScreenConfig& cfg) {
    slot_number = make_bounded_slot(scr, cfg.number_font_size, 0, 0, 400, 300);
}

// ─── Render: Dual ───────────────────────────────────────────────────────────

static void render_dual(lv_obj_t* scr, const RlcdScreenConfig& cfg) {
    slot_dual_top = make_bounded_slot(scr, cfg.dual_top_font_size, 0, 0, 400, 149);
    slot_dual_bot = make_bounded_slot(scr, cfg.dual_bottom_font_size, 0, 151, 400, 149);
    static lv_point_t line_pts[] = {{0, 150}, {400, 150}};
    make_line(scr, line_pts, 3);
}

// ─── Render: Quad ───────────────────────────────────────────────────────────

static void render_quad(lv_obj_t* scr, const RlcdScreenConfig& cfg) {
    const struct { uint8_t fs; int cx; int cy; } quads[] = {
        {cfg.quad_tl_font_size,   0,   0},
        {cfg.quad_tr_font_size, 201,   0},
        {cfg.quad_bl_font_size,   0, 151},
        {cfg.quad_br_font_size, 201, 151},
    };
    for (int i = 0; i < 4; i++)
        slot_quad[i] = make_bounded_slot(scr, quads[i].fs, quads[i].cx, quads[i].cy, 199, 149);
    static lv_point_t h_pts[] = {{0, 150}, {400, 150}};
    static lv_point_t v_pts[] = {{200, 0}, {200, 300}};
    make_line(scr, h_pts, 3);
    make_line(scr, v_pts, 3);
}

// ─── Render: Graph ──────────────────────────────────────────────────────────

// Graph geometry: header across the top, chart below with the scale on the
// left. With a second line the header is taller: both readings side by side.
#define G_CHART_X    46
#define G_CHART_W   346
static int g_hdr_line = 58;
static int g_chart_y  = 68;
static int g_chart_h  = 196;
static bool g_two = false;                 // second line configured

// Second line: drawn as dots (every other reading), so it can be told apart
// from the solid first line in black and white. LVGL 8 can't dash sloped lines.
#define G_DOT_R 2

static void graph_draw_event(lv_event_t* e) {
    lv_obj_draw_part_dsc_t* dsc = lv_event_get_draw_part_dsc(e);
    if (!dsc || dsc->part != LV_PART_ITEMS || !dsc->line_dsc || !dsc->rect_dsc) return;
    bool second = (graph_ser2 && dsc->sub_part_ptr == graph_ser2);
    // Both series share one line and point style while drawing, so set each one's own
    dsc->line_dsc->opa = second ? LV_OPA_TRANSP : LV_OPA_COVER;
    dsc->line_dsc->width = 3;
    bool dot = second && (dsc->id % 2 == 0);
    dsc->rect_dsc->bg_opa = dot ? LV_OPA_COVER : LV_OPA_TRANSP;
    dsc->rect_dsc->radius = LV_RADIUS_CIRCLE;
    if (dot && dsc->draw_area) {
        lv_coord_t cx = (dsc->draw_area->x1 + dsc->draw_area->x2) / 2;
        lv_coord_t cy = (dsc->draw_area->y1 + dsc->draw_area->y2) / 2;
        dsc->draw_area->x1 = cx - G_DOT_R; dsc->draw_area->x2 = cx + G_DOT_R;
        dsc->draw_area->y1 = cy - G_DOT_R; dsc->draw_area->y2 = cy + G_DOT_R;
    }
}

// Current value, right-aligned before the unit, digits centred in the header
static void graph_place_value(const char* txt) {
    if (!slot_graph.value) return;
    if (g_two) {
        place_value(slot_graph.value, txt, 0, 100, 50, 184, 40);
        return;
    }
    int right = 392;
    if (slot_graph.unit) {
        lv_obj_update_layout(slot_graph.unit);
        right = lv_obj_get_x(slot_graph.unit) - 8;
    }
    lv_point_t sz;
    lv_txt_get_size(&sz, txt, &inter_48, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    place_value(slot_graph.value, txt, 0, right - sz.x / 2, g_hdr_line / 2, 400, 60);
}

static String graph_name(const char* path) {
    String d = get_slot_description(path);
    if (d.length() == 0) {
        const char* dot = strrchr(path, '.');
        d = dot ? dot + 1 : path;
    }
    return d;
}

// One half of the two-line header: line sample, name and unit, reading below
static void graph_make_key(lv_obj_t* scr, int x, bool dashed, const char* path,
                           lv_obj_t** desc, lv_obj_t** unit, lv_obj_t** val) {
    static lv_point_t key_pts[2][2];
    lv_point_t* kp = key_pts[dashed ? 1 : 0];
    int ky = 4 + inter_16.line_height / 2;
    kp[0] = {(lv_coord_t)(x + 8), (lv_coord_t)ky};
    kp[1] = {(lv_coord_t)(x + 36), (lv_coord_t)ky};
    if (dashed) {
        for (int i = 0; i < 3; i++) {   // three dots, like the second line
            lv_obj_t* d = lv_obj_create(scr);
            lv_obj_remove_style_all(d);
            lv_obj_set_size(d, G_DOT_R * 2 + 1, G_DOT_R * 2 + 1);
            lv_obj_set_style_radius(d, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_color(d, lv_color_black(), 0);
            lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
            lv_obj_set_pos(d, x + 10 + i * 11 - G_DOT_R, ky - G_DOT_R);
        }
    } else {
        make_line(scr, kp, 3);
    }
    *desc = make_label(scr, &inter_16, graph_name(path).c_str());
    lv_obj_set_width(*desc, 110);
    lv_label_set_long_mode(*desc, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(*desc, x + 44, 4);
    *unit = make_label(scr, &inter_16, "");
    lv_obj_align(*unit, LV_ALIGN_TOP_RIGHT, -(400 - (x + 200)) - 8, 4);
    *val = make_label(scr, &inter_48, "");
    place_value(*val, "--", 0, x + 100, 50, 184, 40);
}

static void render_graph(lv_obj_t* scr, const RlcdScreenConfig& cfg) {
    g_two = cfg.graph_path_2[0] != 0;
    g_hdr_line = g_two ? 76 : 58;
    g_chart_y  = g_hdr_line + 10;
    g_chart_h  = 264 - g_chart_y;

    if (g_two) {
        // Both readings side by side, each with a sample of its line
        graph_make_key(scr, 0, false, cfg.graph_path_1, &slot_graph.desc, &slot_graph.unit, &slot_graph.value);
        graph_make_key(scr, 200, true, cfg.graph_path_2, &graph_desc2, &graph_unit2, &graph_val2);
        static lv_point_t mid_pts[] = {{200, 4}, {200, 70}};
        make_line(scr, mid_pts, 1);
    } else {
        // Name on the left, current value and unit on the right
        slot_graph.desc = make_label(scr, &inter_24, graph_name(cfg.graph_path_1).c_str());
        lv_obj_set_width(slot_graph.desc, 170);
        lv_label_set_long_mode(slot_graph.desc, LV_LABEL_LONG_DOT);
        lv_obj_set_pos(slot_graph.desc, 8, ink_centre_y(&inter_24, 24, g_hdr_line / 2));
        slot_graph.unit = make_label(scr, &inter_24, "");
        lv_obj_align(slot_graph.unit, LV_ALIGN_TOP_RIGHT, -8, ink_centre_y(&inter_24, 24, g_hdr_line / 2));
        slot_graph.value = make_label(scr, &inter_48, "");
        graph_place_value("--");
    }
    static lv_point_t hdr_pts[2];
    hdr_pts[0] = {6, (lv_coord_t)g_hdr_line};
    hdr_pts[1] = {394, (lv_coord_t)g_hdr_line};
    make_line(scr, hdr_pts, 1);

    // Chart: just the lines, dotted lines at the top, middle and bottom of the scale
    graph_chart = lv_chart_create(scr);
    lv_obj_set_size(graph_chart, G_CHART_W, g_chart_h);
    lv_obj_set_pos(graph_chart, G_CHART_X, g_chart_y);
    lv_chart_set_type(graph_chart, cfg.graph_chart_type == RLCD_GRAPH_BAR ?
                      LV_CHART_TYPE_BAR : LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(graph_chart, GRAPH_POINTS);
    lv_chart_set_div_line_count(graph_chart, 3, 0);
    lv_obj_set_style_bg_opa(graph_chart, LV_OPA_TRANSP, 0);
    lv_obj_set_style_radius(graph_chart, 0, 0);
    lv_obj_set_style_pad_all(graph_chart, 0, 0);
    lv_obj_set_style_border_color(graph_chart, lv_color_black(), 0);
    lv_obj_set_style_border_width(graph_chart, 2, 0);
    lv_obj_set_style_border_side(graph_chart, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_line_color(graph_chart, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_line_width(graph_chart, 1, LV_PART_MAIN);
    lv_obj_set_style_line_dash_width(graph_chart, 2, LV_PART_MAIN);
    lv_obj_set_style_line_dash_gap(graph_chart, 5, LV_PART_MAIN);
    lv_obj_set_style_line_width(graph_chart, 3, LV_PART_ITEMS);
    lv_obj_set_style_size(graph_chart, g_two ? 2 : 0, LV_PART_INDICATOR);   // points only for the dotted second line
    lv_obj_set_style_pad_column(graph_chart, 1, 0);              // bar style: gap between bars
    lv_obj_add_event_cb(graph_chart, graph_draw_event, LV_EVENT_DRAW_PART_BEGIN, NULL);

    // Start with default range (will auto-adjust)
    lv_chart_set_range(graph_chart, LV_CHART_AXIS_PRIMARY_Y, 0, 100);

    graph_ser1 = lv_chart_add_series(graph_chart, lv_color_black(), LV_CHART_AXIS_PRIMARY_Y);
    if (g_two)
        graph_ser2 = lv_chart_add_series(graph_chart, lv_color_black(), LV_CHART_AXIS_PRIMARY_Y);

    // Restore data from PSRAM buffer if available
    graph_ensure_buffer(current_screen);
    GraphDataBuffer* gbuf = graph_buffers[current_screen];
    int32_t y_lo = INT32_MAX, y_hi = INT32_MIN;
    int np = 0, start = 0;
    if (gbuf && gbuf->count > 0) {
        np = (gbuf->count < GRAPH_POINTS) ? gbuf->count : GRAPH_POINTS;
        start = (gbuf->count < GRAPH_POINTS) ? 0 : gbuf->write_index;
    }
    lv_chart_series_t* sers[2] = {graph_ser1, graph_ser2};
    for (int k = 0; k < 2; k++) {
        if (!sers[k]) continue;
        for (int i = 0; i < GRAPH_POINTS - np; i++)
            lv_chart_set_next_value(graph_chart, sers[k], LV_CHART_POINT_NONE);
        for (int i = 0; i < np; i++) {
            int idx = (start + i) % GRAPH_POINTS;
            int32_t v = k == 0 ? gbuf->series1[idx] : gbuf->series2[idx];
            lv_chart_set_next_value(graph_chart, sers[k], (lv_coord_t)v);
            if (v == (int32_t)LV_CHART_POINT_NONE) continue;   // gap
            if (v < y_lo) y_lo = v;
            if (v > y_hi) y_hi = v;
        }
    }

    // Scale on the left, level with the top, middle and bottom lines
    lv_obj_t** ylbls[3] = {&graph_y_max_lbl, &graph_y_mid_lbl, &graph_y_min_lbl};
    for (int i = 0; i < 3; i++) {
        lv_obj_t* l = make_label(scr, &inter_16, "");
        lv_obj_set_width(l, G_CHART_X - 6);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_RIGHT, 0);
        int ly = g_chart_y + (g_chart_h * i) / 2;
        lv_obj_set_pos(l, 0, ink_centre_y(&inter_16, 16, ly));
        *ylbls[i] = l;
    }

    // Time along the bottom: how far back the left edge is, and "now" on the right
    {
        uint8_t tr = cfg.graph_time_range;
        if (tr > 4) tr = 0;
        char tb[16];
        snprintf(tb, sizeof(tb), "-%s", graph_range_names[tr]);
        lv_obj_t* t0 = make_label(scr, &inter_16, tb);
        lv_obj_set_pos(t0, G_CHART_X, g_chart_y + g_chart_h + 8);
        lv_obj_t* t1 = make_label(scr, &inter_16, "now");
        lv_obj_align(t1, LV_ALIGN_TOP_RIGHT, -(400 - G_CHART_X - G_CHART_W), g_chart_y + g_chart_h + 8);
    }
    graph_apply_range(y_lo, y_hi, gbuf ? gbuf->scale : 1);
}

// One sample of a path for the graph: whole number at the buffer's scale, or a gap
static int32_t graph_sample(GraphDataBuffer* gbuf, const char* path, bool sets_scale) {
    if (!path || !path[0]) return (int32_t)LV_CHART_POINT_NONE;
    float v = get_sensor_value_by_path(path);
    if (isnan(v)) return (int32_t)LV_CHART_POINT_NONE;
    String si = get_sensor_unit_by_path(path);
    String du;
    float cv = convert_unit(v, si, String(path), du);
    uint8_t sc = sets_scale ? graph_buffer_scale(gbuf, du.c_str())
                            : ((gbuf && gbuf->scale) ? gbuf->scale : graph_scale_for_unit(du.c_str()));
    return graph_point(cv, sc);
}

// ─── Compass helpers ────────────────────────────────────────────────────────

static float norm360(float a) {
    while (a <    0.0f) a += 360.0f;
    while (a >= 360.0f) a -= 360.0f;
    return a;
}

static const char* cardinal_for(float deg) {
    static const char* cards[] = {"N","NE","E","SE","S","SW","W","NW"};
    int i = (int)((norm360(deg) + 22.5f) / 45.0f) % 8;
    return cards[i];
}

static void update_compass_tape(float heading_deg) {
    heading_deg = norm360(heading_deg);

    // Reposition tick marks
    float tick_start = floorf((heading_deg - C_TICK_HALF) / C_TICK_STEP) * C_TICK_STEP;
    for (int i = 0; i < C_N_TICKS; i++) {
        float bearing = norm360(tick_start + i * C_TICK_STEP);
        float offset  = bearing - heading_deg;
        if (offset >  180.0f) offset -= 360.0f;
        if (offset < -180.0f) offset += 360.0f;

        int cx = 200 + (int)(offset * C_PPD);
        bool major = (fmodf(fabsf(bearing) + 0.5f, 10.0f) < 1.0f);
        int tick_h = major ? C_TICK_MAJ_H : C_TICK_MIN_H;

        c_tick_pts[i][0] = {(lv_coord_t)cx, (lv_coord_t)C_TAPE_BOT};
        c_tick_pts[i][1] = {(lv_coord_t)cx, (lv_coord_t)(C_TAPE_BOT - tick_h)};
        if (c_tick_lines[i]) {
            lv_obj_set_style_line_width(c_tick_lines[i], major ? 3 : 2, 0);
            lv_line_set_points(c_tick_lines[i], c_tick_pts[i], 2);
            lv_obj_invalidate(c_tick_lines[i]);
        }
    }

    // Reposition degree/cardinal labels
    float lbl_start = floorf((heading_deg - C_LBL_HALF) / C_LBL_STEP) * C_LBL_STEP;
    for (int i = 0; i < C_N_LABELS; i++) {
        if (!c_deg_lbl[i]) continue;
        float bearing = norm360(lbl_start + i * C_LBL_STEP);
        float offset  = bearing - heading_deg;
        if (offset >  180.0f) offset -= 360.0f;
        if (offset < -180.0f) offset += 360.0f;

        if (fabsf(offset) > (float)C_TICK_HALF) {
            lv_label_set_text(c_deg_lbl[i], "");
            continue;
        }

        int cx = 200 + (int)(offset * C_PPD);
        bool is_card = (fmodf(bearing + 0.5f, 45.0f) < 1.0f);
        char lbuf[8];
        if (is_card) {
            lv_label_set_text(c_deg_lbl[i], cardinal_for(bearing));
            lv_obj_set_style_text_font(c_deg_lbl[i], &inter_24, 0);
        } else {
            snprintf(lbuf, sizeof(lbuf), "%.0f", bearing);
            lv_label_set_text(c_deg_lbl[i], lbuf);
            lv_obj_set_style_text_font(c_deg_lbl[i], &inter_16, 0);
        }
        lv_obj_update_layout(c_deg_lbl[i]);
        int w = lv_obj_get_width(c_deg_lbl[i]);
        int h = lv_obj_get_height(c_deg_lbl[i]);
        lv_obj_set_pos(c_deg_lbl[i], cx - w / 2, C_TAPE_BOT - C_TICK_MAJ_H - h - 2);
    }
}

// ─── Render: Compass ────────────────────────────────────────────────────────

// Heading area (below the tape) and the line under it
#define C_HDG_TOP     (C_TAPE_BOT + 16)
#define C_BOX_TOP     200

static bool compass_has_boxes = false;
static const char* compass_src = "HDG \xC2\xB0M";

static void render_compass(lv_obj_t* scr, const RlcdScreenConfig& cfg) {
    bool isMag = (String(cfg.compass_path).length() == 0 ||
                  String(cfg.compass_path) == "navigation.headingMagnetic");
    compass_src = isMag ? "HDG \xC2\xB0M" : "HDG \xC2\xB0T";

    // Tape baseline (horizontal line)
    static lv_point_t tape_line_pts[] = {{0, C_TAPE_BOT}, {400, C_TAPE_BOT}};
    make_line(scr, tape_line_pts, 3);

    // Tick lines (positioned by update_compass_tape)
    for (int i = 0; i < C_N_TICKS; i++) {
        c_tick_pts[i][0] = {200, C_TAPE_BOT};
        c_tick_pts[i][1] = {200, C_TAPE_BOT};
        c_tick_lines[i] = make_line(scr, c_tick_pts[i], 2);
    }

    // Degree/cardinal labels on tape (positioned by update_compass_tape)
    for (int i = 0; i < C_N_LABELS; i++)
        c_deg_lbl[i] = make_label(scr, &inter_16, "");

    // Fixed pointer under the tape centre
    c_ptr_pts[0][0] = {200, (lv_coord_t)(C_TAPE_BOT + 3)};
    c_ptr_pts[0][1] = {191, (lv_coord_t)(C_TAPE_BOT + 14)};
    c_ptr_pts[1][0] = {200, (lv_coord_t)(C_TAPE_BOT + 3)};
    c_ptr_pts[1][1] = {209, (lv_coord_t)(C_TAPE_BOT + 14)};
    c_ptr_lines[0] = make_line(scr, c_ptr_pts[0], 3);
    c_ptr_lines[1] = make_line(scr, c_ptr_pts[1], 3);

    // Extra values in two boxes along the bottom
    compass_has_boxes = cfg.compass_bl_path[0] || cfg.compass_br_path[0];
    if (compass_has_boxes) {
        static lv_point_t box_line[] = {{0, C_BOX_TOP - 1}, {400, C_BOX_TOP - 1}};
        static lv_point_t box_div[]  = {{200, C_BOX_TOP - 1}, {200, 300}};
        make_line(scr, box_line, 3);
        make_line(scr, box_div, 3);
        if (cfg.compass_bl_path[0])
            slot_compass_bl = make_bounded_slot(scr, RLCD_FONT_72, 0, C_BOX_TOP + 1, 199, 300 - C_BOX_TOP - 1);
        if (cfg.compass_br_path[0])
            slot_compass_br = make_bounded_slot(scr, RLCD_FONT_72, 201, C_BOX_TOP + 1, 199, 300 - C_BOX_TOP - 1);
    }

    // Large heading, with its source and the cardinal point underneath
    val_compass_hdg = make_label(scr, &inter_96, "");
    val_compass_card = make_label(scr, &inter_16, "");
    lv_obj_set_width(val_compass_card, 400);
    lv_obj_set_style_text_align(val_compass_card, LV_TEXT_ALIGN_CENTER, 0);
    int bottom = compass_has_boxes ? C_BOX_TOP - 4 : 296;
    lv_obj_set_pos(val_compass_card, 0, bottom - inter_16.line_height - 2);

    update_compass_tape(0.0f);
}

// Heading text and the line under it ("HDG °T   NE")
static void compass_show_heading(const char* hdg, const char* card) {
    int top = C_HDG_TOP;
    int bottom = (compass_has_boxes ? C_BOX_TOP - 4 : 296) - inter_16.line_height - 4;
    place_value(val_compass_hdg, hdg, compass_has_boxes ? RLCD_FONT_96 : RLCD_FONT_144,
                200, (top + bottom) / 2, 392, bottom - top);
    char b[32];
    snprintf(b, sizeof(b), card && card[0] ? "%s   %s" : "%s", compass_src, card ? card : "");
    set_text_if_changed(val_compass_card, b);
}

// ─── Render: Position ───────────────────────────────────────────────────────

static void render_position(lv_obj_t* scr, const RlcdScreenConfig& cfg) {
    // Three sections, each with a header like the other screens:
    // LAT, LON, then TIME with the date on the right.
    static lv_point_t rule_pts[3][2];
    const char* names[3] = {"LAT", "LON", "TIME"};
    const int top[3] = {0, 100, 200};
    lv_obj_t* right[3];
    for (int i = 0; i < 3; i++) {
        lv_obj_t *left, *rule;
        make_header(scr, 0, top[i], 400, &inter_16, &left, &right[i], &rule, rule_pts[i]);
        lv_label_set_text(left, names[i]);
    }
    val_pos_date = right[2];
    lv_label_set_text(val_pos_date, "--");

    // Values: fixed-width digits so they don't shift as they change,
    // centred in the space under each header
    int hdr = 4 + inter_16.line_height + 3;
    fixed_text_create(val_pos_lat, scr, &inter_48, lv_color_black());
    fixed_text_set(val_pos_lat, "--");
    lv_obj_align(val_pos_lat.row, LV_ALIGN_TOP_MID, 0,
                 ink_centre_y(&inter_48, 48, top[0] + hdr + (100 - hdr) / 2));

    fixed_text_create(val_pos_lon, scr, &inter_48, lv_color_black());
    fixed_text_set(val_pos_lon, "--");
    lv_obj_align(val_pos_lon.row, LV_ALIGN_TOP_MID, 0,
                 ink_centre_y(&inter_48, 48, top[1] + hdr + (100 - hdr) / 2));

    // Time, then the zone in a smaller font
    fixed_text_create(val_pos_time, scr, &inter_48, lv_color_black());
    val_pos_zone = lv_label_create(val_pos_time.row);
    lv_obj_set_style_text_font(val_pos_zone, &inter_24, 0);
    lv_obj_set_style_text_color(val_pos_zone, lv_color_black(), 0);
    lv_obj_set_style_pad_left(val_pos_zone, 10, 0);
    lv_obj_set_style_pad_bottom(val_pos_zone, inter_48.base_line - inter_24.base_line, 0);
    lv_label_set_text(val_pos_zone, "");
    pos_zone_txt[0] = 0;
    {
        int y, mo, d, h, mi, s;
        char zone[12];
        local_time_from_utc("2000-01-01T00:00:00", y, mo, d, h, mi, s, zone, sizeof(zone));
        set_pos_time("--:--:--", zone);
    }
    lv_obj_align(val_pos_time.row, LV_ALIGN_TOP_MID, 0,
                 ink_centre_y(&inter_48, 48, top[2] + hdr + (100 - hdr) / 2));
}

// ─── Render: Unconfigured (splash) ──────────────────────────────────────────

static void render_splash(lv_obj_t* scr, int screen_num) {
    lv_obj_t* title = lv_label_create(scr);
    lv_label_set_text(title, "Marine Display");
    lv_obj_set_style_text_color(title, lv_color_black(), 0);
    lv_obj_set_style_text_font(title, &inter_48, 0);
    lv_obj_align(title, LV_ALIGN_CENTER, 0, -50);

    lv_obj_t* sub = lv_label_create(scr);
    lv_label_set_text(sub, "Boating With The Baileys");
    lv_obj_set_style_text_color(sub, lv_color_black(), 0);
    lv_obj_set_style_text_font(sub, &inter_24, 0);
    lv_obj_align(sub, LV_ALIGN_CENTER, 0, 0);

    char buf[80];
    String ip = WiFi.isConnected() ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
    snprintf(buf, sizeof(buf), "Screen %d - configure via %s", screen_num + 1, ip.c_str());
    lv_obj_t* hint = lv_label_create(scr);
    lv_label_set_text(hint, buf);
    lv_obj_set_style_text_color(hint, lv_color_black(), 0);
    lv_obj_set_style_text_font(hint, &inter_16, 0);
    lv_obj_set_style_text_align(hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(hint, LV_ALIGN_BOTTOM_MID, 0, -20);
}

// ─── Position formatting helpers ────────────────────────────────────────────

// Same values and precision as the 4" Square ("51° 30.195' N"), without the
// spaces so the longest (DMS longitude) fits across this screen.
static void format_coord(char* buf, size_t len, float v, bool is_lat, uint8_t fmt) {
    if (isnan(v)) { snprintf(buf, len, "--"); return; }
    char hem = is_lat ? (v < 0 ? 'S' : 'N') : (v < 0 ? 'W' : 'E');
    float a = fabsf(v);
    if (fmt == RLCD_POS_DMS) {
        int d = (int)a;
        float mf = (a - d) * 60.0f;
        int m = (int)mf;
        float sec = (mf - m) * 60.0f;
        snprintf(buf, len, is_lat ? "%02d\xC2\xB0%02d'%04.1f\"%c" : "%03d\xC2\xB0%02d'%04.1f\"%c",
                 d, m, sec, hem);
    } else if (fmt == RLCD_POS_DDM) {
        int d = (int)a;
        float m = (a - d) * 60.0f;
        snprintf(buf, len, is_lat ? "%02d\xC2\xB0%06.3f'%c" : "%03d\xC2\xB0%06.3f'%c", d, m, hem);
    } else {
        snprintf(buf, len, is_lat ? "%09.6f\xC2\xB0%c" : "%010.6f\xC2\xB0%c", a, hem);
    }
}
static void format_lat(char* buf, size_t len, float lat, uint8_t fmt) { format_coord(buf, len, lat, true, fmt); }
static void format_lon(char* buf, size_t len, float lon, uint8_t fmt) { format_coord(buf, len, lon, false, fmt); }

// ─── Render: Gauge ──────────────────────────────────────────────────────────

// The meter works in whole numbers, so short ranges (0-10 m) run at x10 to
// move the needle in tenths; the labels are divided back.
static int gauge_mul = 1;
#define G_DIAL       240
#define G_DIAL_CY    150
// Reading below the end numbers (min/max labels sit about 65 px under the centre)
#define G_VAL_CY     (G_DIAL_CY + 112)

static void gauge_label_event(lv_event_t* e) {
    lv_obj_draw_part_dsc_t* dsc = lv_event_get_draw_part_dsc(e);
    if (!dsc || dsc->type != LV_METER_DRAW_PART_TICK || !dsc->text || gauge_mul == 1) return;
    lv_snprintf(dsc->text, 16, "%d", (int)(dsc->value / gauge_mul));
}

// Labelled ticks every 1, 2 or 5 (x10^n) so there are about 4-8 numbers
static bool gauge_nice_ticks(int range, int& tick_count, int& major_nth) {
    static const int steps[] = {1, 2, 5, 10, 20, 25, 50, 100, 200, 250, 500, 1000, 2000, 2500, 5000, 10000};
    for (int st : steps) {
        if (range % st != 0 || range / st > 8) continue;
        int minor = (st % 5 == 0 && st >= 5) ? st / 5 : (st % 2 == 0 ? st / 2 : st);
        tick_count = range / minor + 1;
        major_nth = st / minor;
        return tick_count <= 81;
    }
    return false;
}

static void render_gauge(lv_obj_t* scr, const RlcdScreenConfig& cfg) {
    int16_t g_min = cfg.gauge_min;
    int16_t g_max = cfg.gauge_max;
    if (g_max <= g_min) g_max = g_min + 100;

    String desc = get_slot_description(cfg.gauge_path);
    if (desc.length() == 0) {
        const char* dot = strrchr(cfg.gauge_path, '.');
        desc = dot ? dot + 1 : cfg.gauge_path;
    }

    // Header like the other screens: name left, unit right
    gauge_desc_lbl = make_label(scr, &inter_24, desc.c_str());
    lv_obj_set_width(gauge_desc_lbl, cfg.gauge_style == RLCD_GAUGE_RADIAL ? 150 : 270);
    lv_label_set_long_mode(gauge_desc_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(gauge_desc_lbl, 8, 4);
    gauge_unit_lbl = make_label(scr, &inter_24, get_display_unit(cfg.gauge_path).c_str());
    lv_obj_align(gauge_unit_lbl, LV_ALIGN_TOP_RIGHT, -8, 4);

    if (cfg.gauge_style == RLCD_GAUGE_RADIAL) {
        int range = g_max - g_min;
        gauge_mul = (range <= 100) ? 10 : 1;

        gauge_meter = lv_meter_create(scr);
        lv_obj_set_size(gauge_meter, G_DIAL, G_DIAL);
        lv_obj_set_pos(gauge_meter, 200 - G_DIAL / 2, G_DIAL_CY - G_DIAL / 2);
        lv_obj_set_style_bg_opa(gauge_meter, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(gauge_meter, 0, 0);
        lv_obj_set_style_pad_all(gauge_meter, 0, 0);
        lv_obj_set_style_text_font(gauge_meter, &inter_24, LV_PART_TICKS);
        lv_obj_set_style_text_color(gauge_meter, lv_color_black(), LV_PART_TICKS);
        // Needle pivot
        lv_obj_set_style_width(gauge_meter, 18, LV_PART_INDICATOR);
        lv_obj_set_style_height(gauge_meter, 18, LV_PART_INDICATOR);
        lv_obj_set_style_radius(gauge_meter, LV_RADIUS_CIRCLE, LV_PART_INDICATOR);
        lv_obj_set_style_bg_color(gauge_meter, lv_color_black(), LV_PART_INDICATOR);
        lv_obj_set_style_bg_opa(gauge_meter, LV_OPA_COVER, LV_PART_INDICATOR);
        lv_obj_add_event_cb(gauge_meter, gauge_label_event, LV_EVENT_DRAW_PART_BEGIN, NULL);

        lv_meter_scale_t* scale = lv_meter_add_scale(gauge_meter);
        int tick_count, major_nth;
        if (!gauge_nice_ticks(range, tick_count, major_nth)) {
            tick_count = 41; major_nth = 5;
            if (range <= 20) tick_count = range + 1;
            else if (range <= 100) tick_count = range / 2 + 1;
        }
        lv_meter_set_scale_ticks(gauge_meter, scale, tick_count, 2, 10, lv_color_black());
        lv_meter_set_scale_major_ticks(gauge_meter, scale, major_nth, 4, 18, lv_color_black(), 10);
        lv_meter_set_scale_range(gauge_meter, scale, g_min * gauge_mul, g_max * gauge_mul, 270, 135);

        // Dial edge, thickened over the alarm ranges
        lv_meter_indicator_t* ring = lv_meter_add_arc(gauge_meter, scale, 3, lv_color_black(), 0);
        lv_meter_set_indicator_start_value(gauge_meter, ring, g_min * gauge_mul);
        lv_meter_set_indicator_end_value(gauge_meter, ring, g_max * gauge_mul);
        if (cfg.gauge_alert_low != ALERT_OFF && cfg.gauge_alert_low > g_min && cfg.gauge_alert_low < g_max) {
            lv_meter_indicator_t* arc_lo = lv_meter_add_arc(gauge_meter, scale, 10, lv_color_black(), 0);
            lv_meter_set_indicator_start_value(gauge_meter, arc_lo, g_min * gauge_mul);
            lv_meter_set_indicator_end_value(gauge_meter, arc_lo, cfg.gauge_alert_low * gauge_mul);
        }
        if (cfg.gauge_alert_high != ALERT_OFF && cfg.gauge_alert_high > g_min && cfg.gauge_alert_high < g_max) {
            lv_meter_indicator_t* arc_hi = lv_meter_add_arc(gauge_meter, scale, 10, lv_color_black(), 0);
            lv_meter_set_indicator_start_value(gauge_meter, arc_hi, cfg.gauge_alert_high * gauge_mul);
            lv_meter_set_indicator_end_value(gauge_meter, arc_hi, g_max * gauge_mul);
        }

        gauge_needle = lv_meter_add_needle_line(gauge_meter, scale, 5, lv_color_black(), -24);
        lv_meter_set_indicator_value(gauge_meter, gauge_needle, g_min * gauge_mul);
        gauge_needle->opa = LV_OPA_TRANSP;   // shown when data arrives

        // Reading in the open part at the bottom of the dial
        gauge_val_lbl = make_label(scr, &inter_72, "");
        place_value(gauge_val_lbl, "--", RLCD_FONT_72, 200, G_VAL_CY, 176, 56);
    } else {
        // ── Bar gauge ──
        static lv_point_t hdr_pts[] = {{6, 36}, {394, 36}};
        make_line(scr, hdr_pts, 1);

        gauge_val_lbl = make_label(scr, &inter_96, "");
        place_value(gauge_val_lbl, "--", RLCD_FONT_120, 200, 112, 380, 120);

        gauge_bar = lv_bar_create(scr);
        lv_obj_set_size(gauge_bar, 360, 44);
        lv_obj_set_pos(gauge_bar, 20, 196);
        lv_bar_set_range(gauge_bar, g_min, g_max);
        lv_bar_set_value(gauge_bar, g_min, LV_ANIM_OFF);
        lv_obj_set_style_radius(gauge_bar, 0, 0);
        lv_obj_set_style_radius(gauge_bar, 0, LV_PART_INDICATOR);
        lv_obj_set_style_bg_color(gauge_bar, lv_color_white(), 0);
        lv_obj_set_style_bg_opa(gauge_bar, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(gauge_bar, lv_color_black(), 0);
        lv_obj_set_style_border_width(gauge_bar, 3, 0);
        lv_obj_set_style_pad_all(gauge_bar, 4, 0);
        lv_obj_set_style_bg_color(gauge_bar, lv_color_black(), LV_PART_INDICATOR);
        lv_obj_set_style_bg_opa(gauge_bar, LV_OPA_COVER, LV_PART_INDICATOR);

        char lb[16];
        snprintf(lb, sizeof(lb), "%d", g_min);
        gauge_min_lbl = make_label(scr, &inter_24, lb);
        lv_obj_set_pos(gauge_min_lbl, 20, 248);
        snprintf(lb, sizeof(lb), "%d", g_max);
        gauge_max_lbl = make_label(scr, &inter_24, lb);
        lv_obj_align(gauge_max_lbl, LV_ALIGN_TOP_RIGHT, -20, 248);

        // Alarm levels: a mark above and below the bar
        static lv_point_t mk_pts[2][2][2];
        int16_t lv[2] = {cfg.gauge_alert_low, cfg.gauge_alert_high};
        for (int k = 0; k < 2; k++) {
            if (lv[k] == ALERT_OFF || lv[k] <= g_min || lv[k] >= g_max) continue;
            lv_coord_t x = 20 + (int32_t)(lv[k] - g_min) * 360 / (g_max - g_min);
            mk_pts[k][0][0] = {x, 184}; mk_pts[k][0][1] = {x, 196};
            mk_pts[k][1][0] = {x, 240}; mk_pts[k][1][1] = {x, 252};
            make_line(scr, mk_pts[k][0], 4);
            make_line(scr, mk_pts[k][1], 4);
        }
    }
}

// ─── Public API ─────────────────────────────────────────────────────────────

int get_current_screen() {
    return current_screen;
}

void set_current_screen(int screen) {
    if (screen < 0) screen = 0;
    if (screen >= NUM_SCREENS) screen = NUM_SCREENS - 1;
    current_screen = screen;
    render_screen(screen);
}

void render_screen(int screen) {
    if (!LVGL_Lock()) return;

    clear_label_refs();

    lv_obj_t* scr = lv_scr_act();
    lv_obj_clean(scr);

    lv_obj_set_style_bg_color(scr, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    const RlcdScreenConfig& cfg = screen_configs[screen];

    bool configured = false;
    switch (cfg.display_type) {
        case DISPLAY_TYPE_NUMBER:   configured = cfg.number_path[0] != 0; break;
        case DISPLAY_TYPE_DUAL:     configured = cfg.dual_top_path[0] != 0 || cfg.dual_bottom_path[0] != 0; break;
        case DISPLAY_TYPE_QUAD:     configured = cfg.quad_tl_path[0] != 0; break;
        case DISPLAY_TYPE_GRAPH:    configured = cfg.graph_path_1[0] != 0; break;
        case DISPLAY_TYPE_COMPASS:  configured = true; break;
        case DISPLAY_TYPE_POSITION: configured = true; break;
        case DISPLAY_TYPE_GAUGE:    configured = cfg.gauge_path[0] != 0; break;
        case DISPLAY_TYPE_WIND:     configured = true; break;
        default: break;
    }

    if (!configured) {
        render_splash(scr, screen);
    } else {
        switch (cfg.display_type) {
            case DISPLAY_TYPE_NUMBER:   render_number(scr, cfg); break;
            case DISPLAY_TYPE_DUAL:     render_dual(scr, cfg); break;
            case DISPLAY_TYPE_QUAD:     render_quad(scr, cfg); break;
            case DISPLAY_TYPE_GRAPH:    render_graph(scr, cfg); break;
            case DISPLAY_TYPE_COMPASS:  render_compass(scr, cfg); break;
            case DISPLAY_TYPE_POSITION: render_position(scr, cfg); break;
            case DISPLAY_TYPE_GAUGE:    render_gauge(scr, cfg); break;
            case DISPLAY_TYPE_WIND:     rlcd_wind_create(scr, cfg); break;
            default:                    render_splash(scr, screen); break;
        }
    }

    // Always create the remote alert icon overlay (hidden by default)
    create_alert_icon(scr);

    LVGL_Unlock();
    ESP_LOGI(TAG, "Rendered screen %d (type=%d)", screen, cfg.display_type);
}

// Create the remote alert icon overlay (called after screen content is rendered)
static void create_alert_icon(lv_obj_t* scr) {
    remote_alert_icon = lv_label_create(scr);
    lv_label_set_text(remote_alert_icon, LV_SYMBOL_WARNING);
    lv_obj_set_style_text_color(remote_alert_icon, lv_color_white(), 0);
    lv_obj_set_style_text_font(remote_alert_icon, &lv_font_montserrat_16, 0);
    lv_obj_set_style_bg_color(remote_alert_icon, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(remote_alert_icon, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(remote_alert_icon, 3, 0);
    lv_obj_align(remote_alert_icon, LV_ALIGN_TOP_RIGHT, -4, 4);
    lv_obj_add_flag(remote_alert_icon, LV_OBJ_FLAG_HIDDEN);
}

// ─── Alert check helper ─────────────────────────────────────────────────────
// Extract converted int32_t value from a SignalK path, return true if valid.
static bool get_converted_int(const char* path, int32_t &out) {
    if (!path || !path[0]) return false;
    float v = get_sensor_value_by_path(path);
    if (isnan(v)) return false;
    String si_unit = get_sensor_unit_by_path(path);
    String disp_unit;
    float cv = convert_unit(v, si_unit, String(path), disp_unit);
    out = (int32_t)cv;
    return true;
}

// Apply per-zone flash visual effect (invert zone bg/text when flashing)
static void apply_zone_flash() {
    const int zone_ids[] = {FLASH_ZONE_DUAL_TOP, FLASH_ZONE_DUAL_BOT,
                            FLASH_ZONE_QUAD_TL, FLASH_ZONE_QUAD_TR,
                            FLASH_ZONE_QUAD_BL, FLASH_ZONE_QUAD_BR};
    DataSlot* slots[] = {&slot_dual_top, &slot_dual_bot,
                         &slot_quad[0], &slot_quad[1],
                         &slot_quad[2], &slot_quad[3]};
    for (int i = 0; i < 6; i++) {
        if (!slots[i]->container) continue;
        bool inv = is_zone_flash_on(zone_ids[i]);
        if (zone_flash_shown[i] == (int8_t)inv) continue;   // already drawn
        zone_flash_shown[i] = (int8_t)inv;
        lv_color_t fg = inv ? lv_color_white() : lv_color_black();
        lv_obj_set_style_bg_color(slots[i]->container, inv ? lv_color_black() : lv_color_white(), 0);
        lv_obj_set_style_bg_opa(slots[i]->container, inv ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        if (slots[i]->desc)  lv_obj_set_style_text_color(slots[i]->desc,  fg, 0);
        if (slots[i]->value) lv_obj_set_style_text_color(slots[i]->value, fg, 0);
        if (slots[i]->unit)  lv_obj_set_style_text_color(slots[i]->unit,  fg, 0);
        if (slots[i]->rule)  lv_obj_set_style_line_color(slots[i]->rule,  fg, 0);
    }
}

// Check alerts for one screen config (any display type that supports alerts).
// screen_idx identifies which screen config this is.
static void check_screen_alerts(int screen_idx) {
    const RlcdScreenConfig& cfg = screen_configs[screen_idx];
    int32_t iv;

    switch (cfg.display_type) {
        case DISPLAY_TYPE_NUMBER:
            if ((cfg.number_alert_low != ALERT_OFF || cfg.number_alert_high != ALERT_OFF) && get_converted_int(cfg.number_path, iv))
                check_alert(iv, cfg.number_alert_low, cfg.number_alert_high, cfg.number_alert_flash, cfg.number_alert_buzzer, screen_idx, FLASH_ZONE_FULL);
            break;

        case DISPLAY_TYPE_DUAL: {
            if ((cfg.dual_top_alert_low != ALERT_OFF || cfg.dual_top_alert_high != ALERT_OFF) && get_converted_int(cfg.dual_top_path, iv))
                check_alert(iv, cfg.dual_top_alert_low, cfg.dual_top_alert_high, cfg.dual_top_alert_flash, cfg.dual_top_alert_buzzer, screen_idx, FLASH_ZONE_DUAL_TOP);
            if ((cfg.dual_bot_alert_low != ALERT_OFF || cfg.dual_bot_alert_high != ALERT_OFF) && get_converted_int(cfg.dual_bottom_path, iv))
                check_alert(iv, cfg.dual_bot_alert_low, cfg.dual_bot_alert_high, cfg.dual_bot_alert_flash, cfg.dual_bot_alert_buzzer, screen_idx, FLASH_ZONE_DUAL_BOT);
            break;
        }

        case DISPLAY_TYPE_QUAD: {
            const char* qPaths[] = {cfg.quad_tl_path, cfg.quad_tr_path, cfg.quad_bl_path, cfg.quad_br_path};
            const int16_t qLow[] = {cfg.quad_tl_alert_low, cfg.quad_tr_alert_low, cfg.quad_bl_alert_low, cfg.quad_br_alert_low};
            const int16_t qHigh[] = {cfg.quad_tl_alert_high, cfg.quad_tr_alert_high, cfg.quad_bl_alert_high, cfg.quad_br_alert_high};
            const uint8_t qFlash[] = {cfg.quad_tl_alert_flash, cfg.quad_tr_alert_flash, cfg.quad_bl_alert_flash, cfg.quad_br_alert_flash};
            const uint8_t qBuzzer[] = {cfg.quad_tl_alert_buzzer, cfg.quad_tr_alert_buzzer, cfg.quad_bl_alert_buzzer, cfg.quad_br_alert_buzzer};
            const int qZones[] = {FLASH_ZONE_QUAD_TL, FLASH_ZONE_QUAD_TR, FLASH_ZONE_QUAD_BL, FLASH_ZONE_QUAD_BR};
            for (int q = 0; q < 4; q++) {
                if ((qLow[q] != ALERT_OFF || qHigh[q] != ALERT_OFF) && get_converted_int(qPaths[q], iv))
                    check_alert(iv, qLow[q], qHigh[q], qFlash[q], qBuzzer[q], screen_idx, qZones[q]);
            }
            break;
        }

        case DISPLAY_TYPE_GAUGE:
            if ((cfg.gauge_alert_low != ALERT_OFF || cfg.gauge_alert_high != ALERT_OFF) && get_converted_int(cfg.gauge_path, iv))
                check_alert(iv, cfg.gauge_alert_low, cfg.gauge_alert_high, cfg.gauge_alert_flash, cfg.gauge_alert_buzzer, screen_idx, FLASH_ZONE_FULL);
            break;

        default:
            break;
    }
}

// ─── Live value update ──────────────────────────────────────────────────────

void update_screen_values() {
    if (!LVGL_Lock()) return;

    const RlcdScreenConfig& cfg = screen_configs[current_screen];
    char buf[64];

    switch (cfg.display_type) {
        case DISPLAY_TYPE_NUMBER: {
            update_data_slot(slot_number, cfg.number_path);
            break;
        }
        case DISPLAY_TYPE_DUAL: {
            update_data_slot(slot_dual_top, cfg.dual_top_path);
            update_data_slot(slot_dual_bot, cfg.dual_bottom_path);
            break;
        }
        case DISPLAY_TYPE_QUAD: {
            const char* paths[] = {cfg.quad_tl_path, cfg.quad_tr_path,
                                   cfg.quad_bl_path, cfg.quad_br_path};
            for (int i = 0; i < 4; i++) {
                update_data_slot(slot_quad[i], paths[i]);
            }
            break;
        }
        case DISPLAY_TYPE_GRAPH: {
            if (cfg.graph_path_1[0]) {
                graph_ensure_buffer(current_screen);
                GraphDataBuffer* gbuf = graph_buffers[current_screen];
                uint8_t tr = cfg.graph_time_range;
                if (tr > 4) tr = 0;
                unsigned long now = millis();
                bool should_sample = !gbuf || gbuf->last_sample_time == 0 ||
                    (now - gbuf->last_sample_time) >= graph_sample_intervals[tr];

                if (should_sample) {
                    // No data leaves a gap in the line
                    int32_t pv  = graph_sample(gbuf, cfg.graph_path_1, true);
                    int32_t pv2 = graph_sample(gbuf, cfg.graph_path_2, false);
                    if (gbuf) gbuf->last_sample_time = now;
                    graph_buffer_push(current_screen, pv, pv2);

                    if (graph_chart && graph_ser1) {
                        lv_chart_set_next_value(graph_chart, graph_ser1, (lv_coord_t)pv);
                        if (graph_ser2) lv_chart_set_next_value(graph_chart, graph_ser2, (lv_coord_t)pv2);

                        uint16_t pc = lv_chart_get_point_count(graph_chart);
                        int32_t ymin = INT32_MAX, ymax = INT32_MIN;
                        lv_chart_series_t* sers[2] = {graph_ser1, graph_ser2};
                        for (int k = 0; k < 2; k++) {
                            if (!sers[k]) continue;
                            lv_coord_t* ya = lv_chart_get_y_array(graph_chart, sers[k]);
                            for (uint16_t i = 0; i < pc; i++) {
                                if (ya[i] == LV_CHART_POINT_NONE) continue;
                                if (ya[i] < ymin) ymin = ya[i];
                                if (ya[i] > ymax) ymax = ya[i];
                            }
                        }
                        graph_apply_range(ymin, ymax, gbuf && gbuf->scale ? gbuf->scale : 1);
                        lv_chart_refresh(graph_chart);
                    }
                }
                // Current readings, names and units
                float v = get_sensor_value_by_path(cfg.graph_path_1);   // NAN = no data
                if (slot_graph.unit)
                    set_text_if_changed(slot_graph.unit, get_display_unit(cfg.graph_path_1).c_str());
                if (slot_graph.desc) {
                    String d = get_slot_description(cfg.graph_path_1);
                    if (d.length()) set_text_if_changed(slot_graph.desc, d.c_str());
                }
                format_converted_value(buf, sizeof(buf), v, cfg.graph_path_1);
                graph_place_value(buf);
                if (graph_val2) {
                    float v2 = get_sensor_value_by_path(cfg.graph_path_2);
                    format_converted_value(buf, sizeof(buf), v2, cfg.graph_path_2);
                    place_value(graph_val2, buf, 0, 300, 50, 184, 40);
                    set_text_if_changed(graph_unit2, get_display_unit(cfg.graph_path_2).c_str());
                    String d2 = get_slot_description(cfg.graph_path_2);
                    if (d2.length()) set_text_if_changed(graph_desc2, d2.c_str());
                }
            }
            break;
        }
        case DISPLAY_TYPE_COMPASS: {
            float hdg_rad = get_sensor_value_by_path(
                cfg.compass_path[0] ? cfg.compass_path : "navigation.headingMagnetic");
            float deg = 0.0f;
            bool valid = !isnan(hdg_rad);
            if (valid) {
                deg = convert_angle_rad(hdg_rad);
                if (deg < 0) deg += 360.0f;
            }
            if (val_compass_hdg) {
                if (valid) snprintf(buf, sizeof(buf), "%03d\xC2\xB0", ((int)lroundf(deg)) % 360);
                else       snprintf(buf, sizeof(buf), "---\xC2\xB0");
                compass_show_heading(buf, valid ? cardinal_for(deg) : "");
            }
            if (valid && (int)lroundf(deg) != compass_tape_deg) {   // move the tape only when it changes
                compass_tape_deg = (int)lroundf(deg);
                update_compass_tape(deg);
            }
            if (cfg.compass_bl_path[0]) update_data_slot(slot_compass_bl, cfg.compass_bl_path);
            if (cfg.compass_br_path[0]) update_data_slot(slot_compass_br, cfg.compass_br_path);
            break;
        }
        case DISPLAY_TYPE_POSITION: {
            // No position or time for the No data after time: show dashes
            bool pos_ok = !no_data_since(g_nav_pos_ms);
            if (val_pos_lat.row) {
                format_lat(buf, sizeof(buf), pos_ok ? g_nav_latitude : NAN, cfg.pos_format);
                fixed_text_set(val_pos_lat, buf);
            }
            if (val_pos_lon.row) {
                format_lon(buf, sizeof(buf), pos_ok ? g_nav_longitude : NAN, cfg.pos_format);
                fixed_text_set(val_pos_lon, buf);
            }
            int y, mo, d, h, mi, s;
            char zone[12];
            if (no_data_since(g_sk_datetime_ms)) {
                if (val_pos_time.row) fixed_text_set(val_pos_time, "--:--:--");
                if (val_pos_date) set_text_if_changed(val_pos_date, "--");
            } else if (g_sk_datetime[0] && strlen(g_sk_datetime) >= 19 &&
                local_time_from_utc(g_sk_datetime, y, mo, d, h, mi, s, zone, sizeof(zone))) {
                // Shown in the Device page time zone
                if (val_pos_time.row) {
                    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", h, mi, s);
                    set_pos_time(buf, zone);
                }
                if (val_pos_date) {
                    snprintf(buf, sizeof(buf), "%04d-%02d-%02d", y, mo, d);
                    set_text_if_changed(val_pos_date, buf);
                }
            }
            break;
        }
        case DISPLAY_TYPE_GAUGE: {
            if (cfg.gauge_path[0]) {
                float v = get_sensor_value_by_path(cfg.gauge_path);
                if (!isnan(v)) {
                    String si_unit = get_sensor_unit_by_path(cfg.gauge_path);
                    String disp_unit;
                    float cv = convert_unit(v, si_unit, String(cfg.gauge_path), disp_unit);
                    int32_t iv = (int32_t)lroundf(cv * (cfg.gauge_style == RLCD_GAUGE_RADIAL ? gauge_mul : 1));

                    if (cfg.gauge_style == RLCD_GAUGE_RADIAL && gauge_meter && gauge_needle) {
                        if (gauge_needle->opa != LV_OPA_COVER) {
                            gauge_needle->opa = LV_OPA_COVER;
                            lv_obj_invalidate(gauge_meter);
                        }
                        if (gauge_needle->end_value != iv)
                            lv_meter_set_indicator_value(gauge_meter, gauge_needle, iv);
                    } else if (gauge_bar) {
                        lv_bar_set_value(gauge_bar, iv, LV_ANIM_OFF);
                    }
                } else {
                    // No data: hide the needle / empty the bar until it returns
                    if (cfg.gauge_style == RLCD_GAUGE_RADIAL && gauge_meter && gauge_needle) {
                        if (gauge_needle->opa != LV_OPA_TRANSP) {
                            gauge_needle->opa = LV_OPA_TRANSP;
                            lv_obj_invalidate(gauge_meter);
                        }
                    } else if (gauge_bar) {
                        lv_bar_set_value(gauge_bar, lv_bar_get_min_value(gauge_bar), LV_ANIM_OFF);
                    }
                }
                if (gauge_val_lbl) {
                    format_converted_value(buf, sizeof(buf), v, cfg.gauge_path);
                    if (cfg.gauge_style == RLCD_GAUGE_RADIAL)
                        place_value(gauge_val_lbl, buf, RLCD_FONT_72, 200, G_VAL_CY, 176, 56);
                    else
                        place_value(gauge_val_lbl, buf, RLCD_FONT_120, 200, 112, 380, 120);
                }
                if (gauge_unit_lbl)
                    set_text_if_changed(gauge_unit_lbl, get_display_unit(cfg.gauge_path).c_str());
            }
            break;
        }
        case DISPLAY_TYPE_WIND:
            rlcd_wind_update(cfg);
            break;
        default:
            break;
    }

    // ── Background graph data collection for non-visible graph screens ──
    for (int s = 0; s < NUM_SCREENS; s++) {
        if (s == current_screen) continue;
        const RlcdScreenConfig& gcfg = screen_configs[s];
        if (gcfg.display_type != DISPLAY_TYPE_GRAPH || !gcfg.graph_path_1[0]) continue;
        graph_ensure_buffer(s);
        GraphDataBuffer* gbuf = graph_buffers[s];
        if (!gbuf) continue;
        uint8_t tr = gcfg.graph_time_range;
        if (tr > 4) tr = 0;
        unsigned long now = millis();
        if (gbuf->last_sample_time != 0 &&
            (now - gbuf->last_sample_time) < graph_sample_intervals[tr]) continue;
        int32_t gp  = graph_sample(gbuf, gcfg.graph_path_1, true);   // gap when no data
        int32_t gp2 = graph_sample(gbuf, gcfg.graph_path_2, false);
        gbuf->last_sample_time = now;
        graph_buffer_push(s, gp, gp2);
    }

    // ── Alert checks (buzzer + flash) ────────────────────────────────
    alert_cycle_begin();
    if (buzzer_mode == 1) {
        // Global: check all screens
        for (int s = 0; s < NUM_SCREENS; s++)
            check_screen_alerts(s);
    } else if (buzzer_mode == 2) {
        // Per-screen: only active screen
        check_screen_alerts(current_screen);
    } else {
        // Off: still check for flash on active screen (flash is per-screen)
        check_screen_alerts(current_screen);
    }
    alert_cycle_end();
    apply_zone_flash();

    // Remote alert icon: flash when a non-active screen has an alert
    if (remote_alert_icon) {
        if (is_remote_alert_on()) {
            lv_obj_clear_flag(remote_alert_icon, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(remote_alert_icon, LV_OBJ_FLAG_HIDDEN);
        }
    }

    LVGL_Unlock();
}
