#include "psram_alloc.h"
#include "ais_display.h"
#include "ais_targets.h"
#include "plot_draw.h"
#include "signalk_config.h"   // g_nav_latitude / longitude / pos_ms
#include "ui.h"
#include "screen_config_c_api.h"
#include "unit_convert.h"
#include "network_setup.h"   // get_custom_label: COG (slot 0) / SOG (slot 1) overrides
#include <Arduino.h>
#include <math.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <freertos/semphr.h>
#include <esp_heap_caps.h>

// ─── PSRAM JSON allocator (matches signalk_config.cpp pattern) ───────────────
struct PsramAllocatorAis {
    void* allocate(size_t size) { return heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
    void  deallocate(void* ptr) { heap_caps_free(ptr); }
    void* reallocate(void* ptr, size_t new_size) { return heap_caps_realloc(ptr, new_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
};

// ─── Constants ────────────────────────────────────────────────────────────────
#define PLOT_CX          (UI_SCR_W / 2)
#define PLOT_CY          (UI_SCR_H / 2)
#define PLOT_RADIUS      210
#define OWN_SHIP_SIZE     14
#define TARGET_SIZE        8
#define AIS_MAX_NAMES     10      // at most this many targets are named: the nearest
#define NM_TO_METRES   1852.0f
#define DEG_TO_RAD     (M_PI / 180.0f)
#define RAD_TO_DEG     (180.0f / M_PI)

static const float range_nm[]  = { 0.1f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f };
#define AIS_RANGE_MAX_IDX     6
#define AIS_RANGE_DEFAULT_IDX 4   // 5 NM
static const int   ring_count[] = {  5,    5,    5,    4,    5,    5,     4    };
//  ring intervals:               0.02  0.1  0.2   0.5   1.0   2.0    5.0  NM

// ─── AIS target data (written by the NMEA 2000 task: hold the mutex) ─────────
static AisTargets g_ais = {psram_array<AisTarget>(AIS_MAX_TARGETS),   // PSRAM, see psram_alloc.h
                           psram_array<AisName>(AIS_NAME_CACHE), 0, 0};
static SemaphoreHandle_t g_ais_mutex = xSemaphoreCreateMutex();
// Boat position last shown on an AIS screen, which may come from another source
static float g_ais_own_lat = NAN, g_ais_own_lon = NAN;

// Adds or updates a target. Call with the mutex held.
static void ais_put(const AisTarget& a) {
    // The boat position decides which targets are nearest, when the list is full
    const uint32_t now = millis();
    const uint32_t pos_ms = g_nav_pos_ms;
    const bool nav_ok = pos_ms != 0 && (int32_t)(now - pos_ms) < 60000;
    g_ais.put(a, now, nav_ok ? (float)g_nav_latitude : g_ais_own_lat, nav_ok ? (float)g_nav_longitude : g_ais_own_lon);
}

static unsigned long g_ais_last_fetch = 0;
static int           g_ais_fail_count = 0;
static bool          g_ais_self_key_failed = false;
#define AIS_FETCH_INTERVAL_MS 5000
#define AIS_FAIL_BACKOFF_MAX  60000   // back off to 1 min after repeated failures

// ─── What each AIS screen shows ───────────────────────────────────────────────
// The radar is drawn from this (plot_draw_cb, see plot_draw.h).
struct PlotTarget {
    bool shown;
    bool named;
    char name[21];
    lv_point_t p[3];        // triangle: bow, port, starboard
    lv_area_t name_at;
};
struct AisPlot {
    int range_idx;          // -1 = nothing drawn yet
    float rot;              // degrees at the top of the plot
    float lat, lon;         // where the boat is taken to be
    lv_point_t north;       // centre of the N
    PlotTarget t[AIS_MAX_TARGETS];
};
static AisPlot* a_plot = psram_array<AisPlot>(NUM_SCREENS);   // PSRAM, see psram_alloc.h
static AisPlot* g_next = psram_array<AisPlot>(1);             // the one being worked out
static uint32_t a_last_draw[NUM_SCREENS] = {};
static bool     a_force[NUM_SCREENS] = {};                    // set when the screen is built
#define AIS_REDRAW_MS 500     // at most twice a second, and only if something moved

// ─── LVGL objects per screen ─────────────────────────────────────────────────
static lv_obj_t*   a_bg[NUM_SCREENS]        = {};
static lv_obj_t*   a_range_lbl[NUM_SCREENS] = {};
static lv_obj_t*   a_sog_lbl[NUM_SCREENS]   = {};
static lv_obj_t*   a_cog_lbl[NUM_SCREENS]   = {};
static lv_obj_t*   a_tgt_lbl[NUM_SCREENS]   = {};

// A range changed with the buttons is saved when its screen is left (writing to
// flash makes the picture jump, so not while it's being watched), or this long
// after the last press.
#define AIS_RANGE_SAVE_LATEST_MS 300000UL
static int      g_range_save_screen = -1;
static uint32_t g_range_changed_ms = 0;
static uint32_t g_range_tried_ms = 0;       // 0 = not tried yet

// ─── Helpers ──────────────────────────────────────────────────────────────────
static lv_obj_t* screen_obj(int n) {
    switch (n) {
        case 0: return ui_Screen1;  case 1: return ui_Screen2;
        case 2: return ui_Screen3;  case 3: return ui_Screen4;
        case 4: return ui_Screen5;  default: return NULL;
    }
}

static lv_color_t parse_color(const char* hex) {
    if (!hex || hex[0] != '#') return lv_color_white();
    unsigned int r, g, b;
    if (sscanf(hex, "#%02x%02x%02x", &r, &g, &b) == 3)
        return lv_color_make((uint8_t)r, (uint8_t)g, (uint8_t)b);
    return lv_color_white();
}

static float haversine_m(float lat1, float lon1, float lat2, float lon2) {
    float dlat = (lat2 - lat1) * DEG_TO_RAD;
    float dlon = (lon2 - lon1) * DEG_TO_RAD;
    float a = sinf(dlat / 2) * sinf(dlat / 2) +
              cosf(lat1 * DEG_TO_RAD) * cosf(lat2 * DEG_TO_RAD) *
              sinf(dlon / 2) * sinf(dlon / 2);
    float c = 2 * atan2f(sqrtf(a), sqrtf(1 - a));
    return 6371000.0f * c;
}

static float bearing_deg(float lat1, float lon1, float lat2, float lon2) {
    float dlon = (lon2 - lon1) * DEG_TO_RAD;
    float y = sinf(dlon) * cosf(lat2 * DEG_TO_RAD);
    float x = cosf(lat1 * DEG_TO_RAD) * sinf(lat2 * DEG_TO_RAD) -
              sinf(lat1 * DEG_TO_RAD) * cosf(lat2 * DEG_TO_RAD) * cosf(dlon);
    float brg = atan2f(y, x) * RAD_TO_DEG;
    if (brg < 0) brg += 360.0f;
    return brg;
}

// ─── Drawing ──────────────────────────────────────────────────────────────────
static const lv_point_t PLOT_C = { PLOT_CX, PLOT_CY };
static PlotRing (*g_rings)[5] = psram_array<PlotRing[5]>(2);   // [0] = four range rings, [1] = five

static lv_area_t north_area(const lv_point_t& c) {
    return { (lv_coord_t)(c.x - 10), (lv_coord_t)(c.y - 10), (lv_coord_t)(c.x + 10), (lv_coord_t)(c.y + 11) };
}

static void rings_init() {
    for (int k = 4; k <= 5; k++)
        for (int r = 1; r <= k; r++) g_rings[k - 4][r - 1].make((float)(PLOT_RADIUS * r) / k);
}

// Called by LVGL for each area that has to be redrawn: anything outside it is
// skipped by the lv_draw_ functions.
static void plot_draw_cb(lv_event_t* e) {
    const int n = (int)(intptr_t)lv_event_get_user_data(e);
    lv_draw_ctx_t* ctx = lv_event_get_draw_ctx(e);
    const AisPlot& p = a_plot[n];
    if (p.range_idx < 0) return;
    const lv_area_t* at = &lv_event_get_target(e)->coords;     // moves while screens slide
    const lv_point_t o = { at->x1, at->y1 };
    const lv_point_t c = plot_add(o, PLOT_C);

    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.width = 1;

    // Cross hairs
    line.color = lv_color_make(30, 60, 30);
    plot_line(ctx, &line, c, plot_polar(PLOT_RADIUS, 0),   plot_polar(PLOT_RADIUS, 180));
    plot_line(ctx, &line, c, plot_polar(PLOT_RADIUS, 270), plot_polar(PLOT_RADIUS, 90));

    // Range rings (per-range count for clean round intervals)
    line.color = lv_color_make(40, 80, 40);
    line.width = 2;
    const int rings = ring_count[p.range_idx];
    for (int r = 0; r < rings; r++) g_rings[rings - 4][r].draw(ctx, &line, c);

    // Own ship: a diamond, pointing up
    line.color = lv_color_white();
    const lv_coord_t hw = (lv_coord_t)lroundf(OWN_SHIP_SIZE * 0.6f * UI_PX_ASPECT_X);
    const lv_point_t own[4] = { {0, -OWN_SHIP_SIZE}, {hw, 0}, {0, OWN_SHIP_SIZE}, {(lv_coord_t)-hw, 0} };
    for (int i = 0; i < 4; i++) plot_line(ctx, &line, c, own[i], own[(i + 1) % 4]);

    lv_draw_label_dsc_t text;
    lv_draw_label_dsc_init(&text);
    text.font = &inter_16;
    text.align = LV_TEXT_ALIGN_CENTER;

    // North
    text.color = lv_color_make(255, 50, 50);
    lv_area_t na = north_area(p.north);
    lv_area_move(&na, o.x, o.y);
    lv_draw_label(ctx, &text, &na, "N", NULL);

    // Targets, then names on top of them
    line.color = lv_color_make(0, 180, 255);
    for (int t = 0; t < AIS_MAX_TARGETS; t++) {
        if (!p.t[t].shown) continue;
        for (int i = 0; i < 3; i++) plot_line(ctx, &line, o, p.t[t].p[i], p.t[t].p[(i + 1) % 3]);
    }
    text.color = lv_color_make(0, 150, 220);
    for (int t = 0; t < AIS_MAX_TARGETS; t++) {
        if (!p.t[t].shown || !p.t[t].named) continue;
        lv_area_t a = p.t[t].name_at;
        lv_area_move(&a, o.x, o.y);
        lv_draw_label(ctx, &text, &a, p.t[t].name, NULL);
    }
}

// ─── What has changed ────────────────────────────────────────────────────────
static bool same_triangle(const PlotTarget& a, const PlotTarget& b) {
    return a.shown == b.shown && (!a.shown || memcmp(a.p, b.p, sizeof(a.p)) == 0);
}
static bool same_name(const PlotTarget& a, const PlotTarget& b) {
    const bool an = a.shown && a.named, bn = b.shown && b.named;
    return an == bn && (!an || (strcmp(a.name, b.name) == 0 && memcmp(&a.name_at, &b.name_at, sizeof(a.name_at)) == 0));
}

// ─── Range buttons ───────────────────────────────────────────────────────────
extern void tap_reset_ignore_press();      // LVGL_Driver.cpp

static uint8_t range_of(int n) {
    const uint8_t r = screen_configs[n].graph_time_range;      // repurposed for AIS
    return r > AIS_RANGE_MAX_IDX ? AIS_RANGE_DEFAULT_IDX : r;
}

// + zooms in (smaller range), - zooms out
static void zoom_btn_cb(lv_event_t* e) {
    const lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSED) { tap_reset_ignore_press(); return; }   // not one of the 5 taps for full brightness
    if (code != LV_EVENT_CLICKED) return;
    const int v = (int)(intptr_t)lv_event_get_user_data(e);
    const int n = v / 2;
    const int r = range_of(n) + (v % 2 ? -1 : 1);
    if (r < 0 || r > AIS_RANGE_MAX_IDX) return;
    screen_configs[n].graph_time_range = (uint8_t)r;           // drawn by the next update
    g_range_save_screen = n;
    g_range_changed_ms = millis();
    g_range_tried_ms = 0;
    Serial.printf("[AIS] Range %g NM on screen %d\n", range_nm[r], n + 1);
}

static void make_zoom_btn(int n, int plus) {
    const lv_color_t green = lv_color_make(100, 200, 100);
    lv_obj_t* b = lv_btn_create(a_bg[n]);
    lv_obj_set_size(b, 64, 64);
    lv_obj_align(b, LV_ALIGN_BOTTOM_RIGHT, -8, plus ? -80 : -8);
    lv_obj_set_style_radius(b, 10, 0);
    lv_obj_set_style_bg_color(b, lv_color_make(0, 40, 20), 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(b, lv_color_make(40, 100, 40), LV_STATE_PRESSED);
    lv_obj_set_style_border_color(b, green, 0);
    lv_obj_set_style_border_width(b, 2, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(b, zoom_btn_cb, LV_EVENT_ALL, (void*)(intptr_t)(n * 2 + plus));
    lv_obj_t* l = lv_label_create(b);
    lv_label_set_text(l, plus ? "+" : "-");
    lv_obj_set_style_text_font(l, &inter_32, 0);
    lv_obj_set_style_text_color(l, green, 0);
    lv_obj_center(l);
}

// Saves a range changed with the buttons (see AIS_RANGE_SAVE_LATEST_MS)
void ais_display_poll(void) {
    if (g_range_save_screen < 0) return;
    const uint32_t now = millis();
    if (ui_get_current_screen() == g_range_save_screen + 1 && now - g_range_changed_ms < AIS_RANGE_SAVE_LATEST_MS) return;
    if (g_range_tried_ms && now - g_range_tried_ms < 5000) return;
    g_range_tried_ms = now ? now : 1;
    if (save_screen_configs_now()) g_range_save_screen = -1;   // else again in 5 s
}

// ─── Public: Create ──────────────────────────────────────────────────────────
void ais_display_create(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;
    ais_display_destroy(n);

    lv_obj_t* scr = screen_obj(n);
    if (!scr) return;

    // Hide gauge needles and icons (same pattern as compass_display)
    extern lv_obj_t* ui_Needle;    extern lv_obj_t* ui_Needle2;
    extern lv_obj_t* ui_Needle3;   extern lv_obj_t* ui_Needle4;
    extern lv_obj_t* ui_Needle5;
    extern lv_obj_t* ui_Lower_Needle;  extern lv_obj_t* ui_Lower_Needle2;
    extern lv_obj_t* ui_Lower_Needle3; extern lv_obj_t* ui_Lower_Needle4;
    extern lv_obj_t* ui_Lower_Needle5;
    extern lv_obj_t* ui_TopIcon1; extern lv_obj_t* ui_TopIcon2;
    extern lv_obj_t* ui_TopIcon3; extern lv_obj_t* ui_TopIcon4;
    extern lv_obj_t* ui_TopIcon5;
    extern lv_obj_t* ui_BottomIcon1; extern lv_obj_t* ui_BottomIcon2;
    extern lv_obj_t* ui_BottomIcon3; extern lv_obj_t* ui_BottomIcon4;
    extern lv_obj_t* ui_BottomIcon5;
    lv_obj_t* top_n[] = {ui_Needle,ui_Needle2,ui_Needle3,ui_Needle4,ui_Needle5};
    lv_obj_t* bot_n[] = {ui_Lower_Needle,ui_Lower_Needle2,ui_Lower_Needle3,
                         ui_Lower_Needle4,ui_Lower_Needle5};
    lv_obj_t* top_i[] = {ui_TopIcon1,ui_TopIcon2,ui_TopIcon3,ui_TopIcon4,ui_TopIcon5};
    lv_obj_t* bot_i[] = {ui_BottomIcon1,ui_BottomIcon2,ui_BottomIcon3,
                         ui_BottomIcon4,ui_BottomIcon5};
    if (top_n[n]) lv_obj_add_flag(top_n[n], LV_OBJ_FLAG_HIDDEN);
    if (bot_n[n]) lv_obj_add_flag(bot_n[n], LV_OBJ_FLAG_HIDDEN);
    if (top_i[n]) lv_obj_add_flag(top_i[n], LV_OBJ_FLAG_HIDDEN);
    if (bot_i[n]) lv_obj_add_flag(bot_i[n], LV_OBJ_FLAG_HIDDEN);

    // Background panel: the whole 800 px screen, with the round radar drawn in
    // the middle (plot_draw_cb) and the info labels in the corners.
    lv_color_t bg_col = parse_color(screen_configs[n].number_bg_color[0]
                                     ? screen_configs[n].number_bg_color : "#001020");
    a_bg[n] = lv_obj_create(scr);
    lv_obj_set_size(a_bg[n], UI_SCR_W, UI_SCR_H);
    lv_obj_set_pos(a_bg[n], 0, 0);
    lv_obj_set_style_bg_color(a_bg[n], bg_col, 0);
    lv_obj_set_style_bg_opa(a_bg[n], LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(a_bg[n], 0, 0);
    lv_obj_set_style_radius(a_bg[n], 0, 0);
    lv_obj_set_style_pad_all(a_bg[n], 0, 0);
    lv_obj_clear_flag(a_bg[n], LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(a_bg[n], LV_OBJ_FLAG_FLOATING);  // Ignore parent layout

    if (!a_plot || !g_next || !g_rings) return;
    if (!g_rings[0][0].steps) rings_init();
    memset(&a_plot[n], 0, sizeof(a_plot[n]));
    a_plot[n].range_idx = -1;
    a_plot[n].rot = a_plot[n].lat = a_plot[n].lon = NAN;
    lv_obj_add_event_cb(a_bg[n], plot_draw_cb, LV_EVENT_DRAW_MAIN, (void*)(intptr_t)n);

    // Info labels — using inter_16 (project's custom font)
    auto make_label = [&](lv_obj_t*& lbl, const char* txt, lv_color_t col,
                          lv_align_t align, lv_coord_t xofs, lv_coord_t yofs) {
        lbl = lv_label_create(a_bg[n]);
        lv_label_set_text(lbl, txt);
        lv_obj_set_style_text_font(lbl, &inter_16, 0);
        lv_obj_set_style_text_color(lbl, col, 0);
        lv_obj_align(lbl, align, xofs, yofs);
    };

    lv_color_t green = lv_color_make(100, 200, 100);
    lv_color_t grey  = lv_color_make(200, 200, 200);
    make_label(a_range_lbl[n], "",        green, LV_ALIGN_TOP_LEFT,     8,   8);
    make_label(a_tgt_lbl[n],   "TGT: 0", green, LV_ALIGN_TOP_RIGHT,   -8,  8);
    make_label(a_cog_lbl[n],   "COG ---", grey,  LV_ALIGN_BOTTOM_LEFT,  8, -28);
    make_label(a_sog_lbl[n],   "SOG ---", grey,  LV_ALIGN_BOTTOM_LEFT,  8,  -8);

    make_zoom_btn(n, 0);
    make_zoom_btn(n, 1);

    a_force[n] = true;      // draw on the next update

    Serial.printf("[AIS] Display created on screen %d\n", n);
}

// ─── Public: Update ──────────────────────────────────────────────────────────
// Works out where everything goes, at most twice a second, and has only what
// has changed redrawn.
void ais_display_update(int n, float own_lat, float own_lon,
                        float own_cog, float own_sog, float own_hdg) {
    if (n < 0 || n >= NUM_SCREENS) return;
    if (!a_bg[n] || !a_plot || !g_next) return;
    g_ais_own_lat = own_lat;
    g_ais_own_lon = own_lon;

    const uint32_t now = millis();
    if (!a_force[n] && now - a_last_draw[n] < AIS_REDRAW_MS) return;

    AisPlot& cur = a_plot[n];
    AisPlot& next = *g_next;
    next = cur;
    for (int t = 0; t < AIS_MAX_TARGETS; t++) next.t[t].shown = next.t[t].named = false;

    next.range_idx = range_of(n);
    const float range = range_nm[next.range_idx];
    const float range_m = range * NM_TO_METRES;

    // Head-up: rotated by heading, falling back to COG. Small wobbles (half a
    // degree, about a pixel) are left out, or the plot would never be still.
    const float ref = !isnan(own_hdg) ? own_hdg : !isnan(own_cog) ? own_cog : 0.0f;
    if (isnan(cur.rot) || fabsf(remainderf(ref - cur.rot, 360.0f)) > 0.5f) next.rot = ref;
    const bool have_own = !isnan(own_lat) && !isnan(own_lon);
    if (!have_own || isnan(cur.lat) || next.range_idx != cur.range_idx ||
        haversine_m(own_lat, own_lon, cur.lat, cur.lon) > range_m / PLOT_RADIUS) {
        next.lat = have_own ? own_lat : NAN;
        next.lon = have_own ? own_lon : NAN;
    }
    next.north = plot_add(PLOT_C, plot_polar(PLOT_RADIUS + 12, -next.rot));

    // ── Targets ──────────────────────────────────────────────────────────────
    if (!g_ais_mutex || !xSemaphoreTake(g_ais_mutex, pdMS_TO_TICKS(20))) return;   // try again next time
    int visible = 0;
    float dist[AIS_MAX_TARGETS];
    const uint32_t now_locked = millis();   // not now: a target may have arrived since
    for (int t = 0; t < g_ais.count && have_own; t++) {
        const AisTarget& tg = g_ais.t[t];
        if (AisTargets::expired(tg, now_locked)) continue;     // not heard from for 10 minutes
        dist[t] = haversine_m(next.lat, next.lon, tg.lat, tg.lon);
        if (!(dist[t] <= range_m)) continue;

        PlotTarget& pt = next.t[t];
        const lv_point_t c = plot_add(PLOT_C, plot_polar(dist[t] / range_m * PLOT_RADIUS,
                                      bearing_deg(next.lat, next.lon, tg.lat, tg.lon) - next.rot));
        // Triangle pointing along the target's COG
        const float ta = (isnan(tg.cog) ? 0.0f : tg.cog) - next.rot;
        pt.p[0] = plot_add(c, plot_polar(TARGET_SIZE, ta));
        pt.p[1] = plot_add(c, plot_polar(TARGET_SIZE * 0.5f, ta + 137.5f));
        pt.p[2] = plot_add(c, plot_polar(TARGET_SIZE * 0.5f, ta - 137.5f));
        pt.shown = true;
        visible++;

        // Name under the triangle: the MMSI until it's known
        memset(pt.name, 0, sizeof(pt.name));
        if (tg.name[0]) AisTargets::copy_name(pt.name, tg.name);
        else if (tg.mmsi) snprintf(pt.name, sizeof(pt.name), "%lu", (unsigned long)tg.mmsi);
        lv_point_t sz;
        lv_txt_get_size(&sz, pt.name, &inter_16, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        pt.name_at.x1 = c.x - sz.x / 2 - 1;
        pt.name_at.x2 = pt.name_at.x1 + sz.x + 2;
        pt.name_at.y1 = c.y + TARGET_SIZE + 2;
        pt.name_at.y2 = pt.name_at.y1 + sz.y;
    }
    xSemaphoreGive(g_ais_mutex);

    // Name them all, or the nearest AIS_MAX_NAMES if there are more
    for (int t = 0; t < AIS_MAX_TARGETS; t++) {
        if (!next.t[t].shown || !next.t[t].name[0]) continue;
        int nearer = 0;
        for (int u = 0; u < AIS_MAX_TARGETS; u++)
            if (next.t[u].shown && (dist[u] < dist[t] || (dist[u] == dist[t] && u < t))) nearer++;
        next.t[t].named = nearer < AIS_MAX_NAMES;
    }

    // ── Redraw what's different ──────────────────────────────────────────────
    a_last_draw[n] = now;
    a_force[n] = false;
    if (next.range_idx != cur.range_idx) {
        lv_obj_invalidate(a_bg[n]);                            // rings and everything on them
    } else {
        DirtyAreas d;
        if (next.north.x != cur.north.x || next.north.y != cur.north.y) {
            d.add(north_area(cur.north));
            d.add(north_area(next.north));
        }
        for (int t = 0; t < AIS_MAX_TARGETS; t++) {
            if (!same_triangle(cur.t[t], next.t[t])) {
                if (cur.t[t].shown)  d.add(cur.t[t].p, 3, 2);
                if (next.t[t].shown) d.add(next.t[t].p, 3, 2);
            }
            if (!same_name(cur.t[t], next.t[t])) {
                if (cur.t[t].shown && cur.t[t].named)   d.add(cur.t[t].name_at);
                if (next.t[t].shown && next.t[t].named) d.add(next.t[t].name_at);
            }
        }
        d.flush(a_bg[n]);
    }
    cur = next;

    // ── Info labels (one that says the same isn't redrawn: LVGL_Driver.cpp) ──
    char buf[48];
    snprintf(buf, sizeof(buf), range >= 1.0f ? "%.0f NM" : "%.1f NM", range);
    lv_label_set_text(a_range_lbl[n], buf);

    const char* l = get_custom_label(n, 1);
    if (!l[0]) l = "SOG";
    if (isnan(own_sog)) snprintf(buf, sizeof(buf), "%s ---", l);
    else snprintf(buf, sizeof(buf), "%s %.1f %s", l, own_sog, speed_unit_label());
    lv_label_set_text(a_sog_lbl[n], buf);

    l = get_custom_label(n, 0);
    if (!l[0]) l = "COG";
    if (isnan(own_cog)) snprintf(buf, sizeof(buf), "%s ---", l);
    else snprintf(buf, sizeof(buf), "%s %03d\xc2\xb0", l, (((int)lroundf(own_cog) % 360) + 360) % 360);
    lv_label_set_text(a_cog_lbl[n], buf);

    snprintf(buf, sizeof(buf), "TGT: %d", visible);
    lv_label_set_text(a_tgt_lbl[n], buf);
}

// ─── Public: Destroy ─────────────────────────────────────────────────────────
void ais_display_destroy(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;

    if (a_bg[n]) { lv_obj_del(a_bg[n]); a_bg[n] = NULL; }
    a_range_lbl[n] = NULL;
    a_sog_lbl[n] = NULL;
    a_cog_lbl[n] = NULL;
    a_tgt_lbl[n] = NULL;
}

// ─── Public: Fetch AIS targets from Signal K REST API ────────────────────────
void ais_fetch_targets(const char* server_ip, uint16_t server_port) {
    if (!server_ip || server_ip[0] == '\0' || server_port == 0) return;
    // Don't attempt HTTP when WiFi isn't connected (AP mode) — the request
    // would block for the full timeout and freeze the display.
    if (WiFi.status() != WL_CONNECTED) return;

    unsigned long now = millis();
    // Back off on repeated failures: 5s → 10s → 20s → 40s → 60s cap
    unsigned long interval = AIS_FETCH_INTERVAL_MS;
    if (g_ais_fail_count > 0) {
        interval = AIS_FETCH_INTERVAL_MS * (1U << min(g_ais_fail_count, 4));
        if (interval > AIS_FAIL_BACKOFF_MAX) interval = AIS_FAIL_BACKOFF_MAX;
    }
    if (now - g_ais_last_fetch < interval) return;
    g_ais_last_fetch = now;

    // Fetch own vessel identifier from Signal K (e.g. "vessels.urn:mrn:imo:mmsi:123456789")
    // Cache it — it never changes during a session.
    static String self_key;
    if (self_key.isEmpty() && !g_ais_self_key_failed) {
        HTTPClient hSelf;
        char selfUrl[128];
        snprintf(selfUrl, sizeof(selfUrl), "http://%s:%u/signalk/v1/api/self", server_ip, server_port);
        hSelf.setTimeout(1000);
        hSelf.begin(selfUrl);
        if (hSelf.GET() == 200) {
            self_key = hSelf.getString();
            self_key.replace("\"", "");      // strip JSON quotes
            // Strip leading "vessels." prefix so it matches the key in /vessels
            if (self_key.startsWith("vessels.")) self_key = self_key.substring(8);
            Serial.printf("[AIS] Own vessel key: %s\n", self_key.c_str());
        } else {
            g_ais_self_key_failed = true;  // don't retry every cycle
            Serial.println("[AIS] self-key fetch failed, will retry after backoff");
        }
        hSelf.end();
    }

    HTTPClient http;
    char url[128];
    snprintf(url, sizeof(url), "http://%s:%u/signalk/v1/api/vessels", server_ip, server_port);
    http.setTimeout(1500);
    http.begin(url);
    int httpCode = http.GET();
    if (httpCode != 200) {
        http.end();
        g_ais_fail_count++;
        if (g_ais_fail_count == 1) Serial.printf("[AIS] vessels fetch failed (%d), backing off\n", httpCode);
        return;
    }

    // Success — reset failure tracking
    g_ais_fail_count = 0;
    g_ais_self_key_failed = false;

    String payload = http.getString();
    http.end();

    BasicJsonDocument<PsramAllocatorAis> doc(16384);
    DeserializationError err = deserializeJson(doc, payload);
    if (err) {
        Serial.printf("[AIS] JSON parse error: %s\n", err.c_str());
        return;
    }

    if (!xSemaphoreTake(g_ais_mutex, pdMS_TO_TICKS(100))) return;

    g_ais.count = 0;      // rebuilt from the reply
    JsonObject vessels = doc.as<JsonObject>();
    for (JsonPair kv : vessels) {
        const char* key = kv.key().c_str();
        if (strcmp(key, "self") == 0) continue;
        // Skip own vessel (matched via /signalk/v1/api/self)
        if (self_key.length() > 0 && self_key.equals(key)) continue;

        JsonObject vessel = kv.value().as<JsonObject>();
        if (!vessel.containsKey("navigation")) continue;

        JsonObject nav = vessel["navigation"];
        if (!nav.containsKey("position")) continue;

        JsonObject pos = nav["position"];
        float lat = NAN, lon = NAN;
        if (pos.containsKey("value")) {
            JsonObject pv = pos["value"].as<JsonObject>();
            if (pv.containsKey("latitude"))  lat = pv["latitude"].as<float>();
            if (pv.containsKey("longitude")) lon = pv["longitude"].as<float>();
        } else {
            if (pos.containsKey("latitude"))  lat = pos["latitude"].as<float>();
            if (pos.containsKey("longitude")) lon = pos["longitude"].as<float>();
        }
        if (isnan(lat) || isnan(lon)) continue;

        AisTarget tgt = {};
        tgt.lat = lat;
        tgt.lon = lon;

        // COG (Signal K stores radians)
        tgt.cog = 0;
        if (nav.containsKey("courseOverGroundTrue")) {
            JsonVariant cogv = nav["courseOverGroundTrue"];
            tgt.cog = convert_angle_rad(cogv.containsKey("value") ? cogv["value"].as<float>() : cogv.as<float>());
        }

        // SOG (Signal K stores m/s)
        tgt.sog = 0;
        if (nav.containsKey("speedOverGround")) {
            JsonVariant sogv = nav["speedOverGround"];
            float sog_ms = sogv.containsKey("value") ? sogv["value"].as<float>() : sogv.as<float>();
            tgt.sog = convert_speed(sog_ms);
        }

        // Vessel name
        if (vessel.containsKey("name")) {
            const char* nm = vessel["name"].is<const char*>() ? vessel["name"].as<const char*>() : NULL;
            if (!nm && vessel["name"].containsKey("value"))
                nm = vessel["name"]["value"].as<const char*>();
            if (nm) AisTargets::copy_name(tgt.name, nm);
        }

        // MMSI
        const char* m = vessel.containsKey("mmsi") ? vessel["mmsi"].as<const char*>() : key;
        if (m) tgt.mmsi = strtoul(m, NULL, 10);     // 0 for a key that isn't a number

        ais_put(tgt);
    }

    xSemaphoreGive(g_ais_mutex);
}

// ─── N2K AIS target update (called from NMEA 2000 PGN handlers) ─────────────
void ais_n2k_update_position(uint32_t mmsi, double lat, double lon,
                             double cog_deg, double sog_kn) {
    // Filter own vessel by MMSI
    extern volatile uint32_t g_own_mmsi;   // not saved_own_mmsi: see network_setup.cpp
    if (g_own_mmsi != 0 && g_own_mmsi == mmsi) return;

    AisTarget a = {};
    a.mmsi = mmsi;
    a.lat = (float)lat;
    a.lon = (float)lon;
    a.cog = (float)cog_deg;
    a.sog = (float)sog_kn;
    if (!xSemaphoreTake(g_ais_mutex, pdMS_TO_TICKS(50))) return;
    ais_put(a);
    xSemaphoreGive(g_ais_mutex);
}

void ais_n2k_update_name(uint32_t mmsi, const char* name) {
    if (!name || !name[0]) return;
    // Filter own vessel by MMSI
    extern volatile uint32_t g_own_mmsi;   // not saved_own_mmsi: see network_setup.cpp
    if (g_own_mmsi != 0 && g_own_mmsi == mmsi) return;

    if (!xSemaphoreTake(g_ais_mutex, pdMS_TO_TICKS(50))) return;
    g_ais.put_name(mmsi, name);
    xSemaphoreGive(g_ais_mutex);
}
