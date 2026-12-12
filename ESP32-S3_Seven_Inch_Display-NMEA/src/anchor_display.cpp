// anchor_display.cpp — Anchor alarm with top-down chart view
//
// Layout (full 800×480 panel; the ring is sized by the map height):
//   - Full black background
//   - Alarm circle, ALARM_RING_R px from the centre
//   - Anchor icon at centre (dim until it's set)
//   - Boat arrow plotted relative to anchor using current GPS
//   - Track (PSRAM ring buffer, one point per 5 s), recorded while the anchor is set
//   - [Drop Here] button → set anchor at current boat position; then it's
//     [Anchor Set], which lifts it
//   - Arrow pad → move the anchor: the new spot flashes until the tick places it
//   - [Track] button → clear the track
//   - [−] / [+] buttons → adjust alarm radius in 5 m steps
//   - [ALARM ON/OFF] toggle → arm/disarm the alarm
//   - Status bar: distance, bearing, max-drift, radius
//
// Scale: the alarm ring is always at ALARM_RING_R pixels from the screen
// centre.  1 pixel = alarm_radius_m / ALARM_RING_R  metres.
//
// The alarm runs for every anchor screen, shown or not (anchor_alarm_check),
// and shows as a banner over whichever screen is up: this board has no buzzer.

#include "anchor_display.h"
#include "anchor_gps.h"
#include "plot_draw.h"
#include "psram_alloc.h"
#include "screen_config_c_api.h"
#include "signalk_config.h"
#include "nmea2000_config.h"
#include "ui_Settings.h"
#include "network_setup.h"   // get_custom_label: depth label override (slot 0)
#include "unit_convert.h"
#include <math.h>
#include <Preferences.h>
#include <Arduino.h>

// ── UI screen object helpers ─────────────────────────────────────────────────
#include "ui.h"

// ── Constants ────────────────────────────────────────────────────────────────
#define SCR_W       UI_SCR_W
#define SCR_H       UI_SCR_H
#define CX          (SCR_W / 2)
#define CY          (SCR_H / 2)

// Alarm ring: leaves room above and below it for a boat that has left it
#define ALARM_RING_R    172          // pixels

// The boat arrow is kept this far inside the edges of the map
#define BOAT_MARGIN     12           // pixels

// Bottom status/button band height
#define STATUS_H        90

// Map area height (above status band)
#define MAP_H           (SCR_H - STATUS_H)
#define MAP_CY          (MAP_H / 2)   // 195

// Track buffer (PSRAM ring, one point per 5 s)
#define TRACK_MAX       1200          // 100 minutes at 5 s/pt
#define TRACK_INTERVAL_MS   5000UL

// Radius limits and step
#define RADIUS_MIN_M    10.0f
#define RADIUS_MAX_M    95.0f
#define RADIUS_STEP_M   5.0f

// Alarm ring colour
#define ALARM_COL_ARMED     lv_color_make(220,  60,  60)   // red
#define ALARM_COL_DISARMED  lv_color_make( 80, 120, 200)   // muted blue

// Track: at most this many points are drawn (thinned out when there are more),
// the last 10 minutes brighter
#define TRACK_SHOW_MAX   300
#define TRACK_NEW_PTS    (600000UL / TRACK_INTERVAL_MS)
#define TRACK_COL_NEW   lv_color_make(100, 210, 120)
#define TRACK_COL_OLD   lv_color_make( 40, 110,  65)

// Boat colour
#define BOAT_COL        lv_color_white()

// Anchor colour
#define ANCHOR_COL      lv_color_make(255, 200,  50)        // amber
#define ANCHOR_COL_DIM  lv_color_make(120,  95,  30)        // not set, or while it's being moved

// Moving the anchor with the arrows: cancelled if not placed this long after
// the last press
#define ANCHOR_MOVE_CANCEL_MS 10000UL

// The map is redrawn at most this often, and then only the areas that changed
#define MAP_REDRAW_MS   500

// Arrow pad (bottom right of the map)
#define DPAD_BTN        52
#define DPAD_GAP        4

extern void tap_reset_ignore_press();      // LVGL_Driver.cpp

// ── Per-screen LVGL objects ───────────────────────────────────────────────────
static lv_obj_t* a_bg[NUM_SCREENS];        // full-screen bg
static lv_obj_t* a_map[NUM_SCREENS];       // map area, drawn by map_draw_cb

// Status-band label (distance, bearing, max-drift, radius)
static lv_obj_t* a_status_lbl[NUM_SCREENS];

// Depth label (top-left corner of map area)
static lv_obj_t* a_depth_lbl[NUM_SCREENS];

// Alarm toggle button label
static lv_obj_t* a_alarm_lbl[NUM_SCREENS];

// Radius label
static lv_obj_t* a_radius_lbl[NUM_SCREENS];

// Drop Here / Anchor Set button, with a timer while it shows something else
static lv_obj_t* a_drop_btn[NUM_SCREENS];
static lv_obj_t* a_drop_lbl[NUM_SCREENS];
static lv_timer_t* a_drop_timer[NUM_SCREENS];
static bool a_lift_asked[NUM_SCREENS];     // it says "Lift anchor?"

// Arrow pad centre button: home, or a tick while the anchor is being moved
static lv_obj_t* a_home_btn[NUM_SCREENS];
static lv_obj_t* a_home_lbl[NUM_SCREENS];

static bool a_created[NUM_SCREENS] = {};
static bool a_depth_lbl_used[NUM_SCREENS] = {};

// ── Per-screen anchor state ───────────────────────────────────────────────────
struct AnchorState {
    float   anchor_lat;          // NAN = not set
    float   anchor_lon;
    float   radius_m;            // alarm radius in metres
    bool    alarm_armed;
    float   max_drift_m;         // maximum observed distance since arm
    // Track ring buffer (PSRAM)
    float*  track_lat;
    float*  track_lon;
    uint16_t track_head;         // next write index
    uint16_t track_count;        // number of valid points
    uint32_t track_total;        // points ever recorded
    uint32_t last_track_ms;      // last time a track point was stored
    bool    alarming;            // outside the circle or no GPS (for the log)
    // Last own-boat position (for tap-to-anchor coordinate conversion)
    float   last_own_lat;
    float   last_own_lon;
    // Where the anchor is being moved to with the arrows (NAN = it isn't)
    float   move_lat;
    float   move_lon;
    uint32_t move_ms;            // last arrow press
};

static AnchorState g_state[NUM_SCREENS];
static bool g_state_loaded[NUM_SCREENS] = {};   // anchor, radius and alarm read from NVS
static AnchorGps g_gps[NUM_SCREENS];            // position, bad fixes left out

// What the banner shows: the first screen that is alarming
enum AnchorAlarmKind { AA_NONE = 0, AA_OUTSIDE, AA_NO_GPS };
static AnchorAlarmKind g_alarm_kind = AA_NONE;
static float g_alarm_dist = NAN;

// What the map shows (map_draw_cb, see plot_draw.h)
enum { ANCHOR_UNSET = 0, ANCHOR_SET, ANCHOR_MOVING };
struct AnchorMap {
    uint8_t  anchor;             // ANCHOR_...
    bool     armed;
    bool     boat_shown;
    bool     flash;              // the new spot is lit
    lv_point_t boat[3];
    lv_point_t move;             // the new spot
    int      np, split;          // track points; from split on it's recent
    lv_point_t track[TRACK_SHOW_MAX];
};
static AnchorMap* g_map = psram_array<AnchorMap>(NUM_SCREENS);
static AnchorMap* g_next = psram_array<AnchorMap>(1);        // the one being worked out
static PlotRing*  g_ring = psram_array<PlotRing>(1);         // the alarm circle
static uint32_t g_last_draw_ms[NUM_SCREENS];
static bool g_force_draw[NUM_SCREENS];      // set when the screen is built

// ── Bearing from point1 to point2 (degrees, 0=N) ────────────────────────────
static float bearing_deg(float lat1, float lon1, float lat2, float lon2) {
    float dlon = (lon2 - lon1) * (float)DEG_TO_RAD;
    float y = sinf(dlon) * cosf(lat2 * (float)DEG_TO_RAD);
    float x = cosf(lat1 * (float)DEG_TO_RAD) * sinf(lat2 * (float)DEG_TO_RAD) -
              sinf(lat1 * (float)DEG_TO_RAD) * cosf(lat2 * (float)DEG_TO_RAD) * cosf(dlon);
    float b = atan2f(y, x) * (float)RAD_TO_DEG;
    if (b < 0) b += 360.0f;
    return b;
}

// ── Get screen parent object ─────────────────────────────────────────────────
static lv_obj_t* get_screen_obj(int s) {
    switch (s) {
        case 0: return ui_Screen1;
        case 1: return ui_Screen2;
        case 2: return ui_Screen3;
        case 3: return ui_Screen4;
        case 4: return ui_Screen5;
        default: return NULL;
    }
}

static lv_obj_t* get_bg_img_obj(int s) {
    switch (s) {
        case 0: return ui_RevTemp;
        case 1: return ui_RevFuel;
        case 2: return ui_TempExhaust;
        case 3: return ui_FuelTemp;
        case 4: return ui_OilTemp;
        default: return NULL;
    }
}

// ── Drawing ──────────────────────────────────────────────────────────────────
#define ANCHOR_ICON_R 20         // it all fits within this many pixels of its centre

static void draw_anchor(lv_draw_ctx_t* ctx, const lv_point_t& c, lv_color_t col) {
    auto pt = [](float x, float y) -> lv_point_t {
        return { (lv_coord_t)lroundf(x * UI_PX_ASPECT_X), (lv_coord_t)lroundf(y) };
    };
    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.color = col;
    line.width = 3;
    line.round_start = line.round_end = 1;
    plot_line(ctx, &line, c, pt(-10, -5), pt(10, -5));       // stock
    plot_line(ctx, &line, c, pt(0, -9), pt(0, 17));          // shank
    lv_point_t last = {};
    for (int i = 0; i <= 8; i++) {                            // arms
        const float a = (20.0f + 140.0f * i / 8) * (float)DEG_TO_RAD;
        const lv_point_t q = pt(14.4f * cosf(a), 2.6f + 14.4f * sinf(a));
        if (i) plot_line(ctx, &line, c, last, q);
        if (i == 0) plot_line(ctx, &line, c, q, pt(18.5f, 1.5f));    // flukes
        if (i == 8) plot_line(ctx, &line, c, q, pt(-18.5f, 1.5f));
        last = q;
    }
    lv_draw_rect_dsc_t ring;                                  // ring at the top
    lv_draw_rect_dsc_init(&ring);
    ring.bg_opa = LV_OPA_TRANSP;
    ring.border_color = col;
    ring.border_width = 2;
    ring.radius = LV_RADIUS_CIRCLE;
    const lv_area_t ra = { (lv_coord_t)(c.x - 5), (lv_coord_t)(c.y - 19), (lv_coord_t)(c.x + 5), (lv_coord_t)(c.y - 9) };
    lv_draw_rect(ctx, &ring, &ra);
}

// Called by LVGL for each area that has to be redrawn: anything outside it is
// skipped by the lv_draw_ functions.
static void map_draw_cb(lv_event_t* e) {
    const int n = (int)(intptr_t)lv_event_get_user_data(e);
    const AnchorMap& m = g_map[n];
    lv_draw_ctx_t* ctx = lv_event_get_draw_ctx(e);
    const lv_area_t* at = &lv_event_get_target(e)->coords;    // moves while screens slide
    const lv_point_t o = { at->x1, at->y1 };
    const lv_point_t c = { (lv_coord_t)(o.x + CX), (lv_coord_t)(o.y + MAP_CY) };

    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.width = 2;
    line.round_start = line.round_end = 1;
    for (int i = 0; i + 1 < m.np; i++) {
        line.color = i < m.split ? TRACK_COL_OLD : TRACK_COL_NEW;
        plot_line(ctx, &line, o, m.track[i], m.track[i + 1]);
    }

    line.round_start = line.round_end = 0;
    line.color = m.armed ? ALARM_COL_ARMED : ALARM_COL_DISARMED;
    g_ring->draw(ctx, &line, c);
    draw_anchor(ctx, c, m.anchor == ANCHOR_SET ? ANCHOR_COL : ANCHOR_COL_DIM);

    if (m.anchor == ANCHOR_MOVING) {                          // where it would go, and its circle
        const lv_point_t mv = plot_add(o, m.move);
        line.width = 1;
        line.color = ANCHOR_COL_DIM;
        g_ring->draw(ctx, &line, mv);
        if (m.flash) draw_anchor(ctx, mv, ANCHOR_COL);
    }

    if (m.boat_shown) {
        lv_draw_rect_dsc_t fill;
        lv_draw_rect_dsc_init(&fill);
        fill.bg_color = BOAT_COL;
        const lv_point_t p[3] = { plot_add(o, m.boat[0]), plot_add(o, m.boat[1]), plot_add(o, m.boat[2]) };
        lv_draw_triangle(ctx, &fill, p);
    }
}

// A position on the map, in pixels. ref: what's at the centre
static lv_point_t map_point(float lat, float lon, float ref_lat, float ref_lon, float px_per_m) {
    const float north = (lat - ref_lat) * 111111.0f;
    const float east  = (lon - ref_lon) * 111111.0f * cosf(ref_lat * (float)DEG_TO_RAD);
    // Far off the map, but within what a pixel coordinate can hold
    const float x = constrain(CX + east * px_per_m * UI_PX_ASPECT_X, -2000.0f, 2800.0f);
    const float y = constrain(MAP_CY - north * px_per_m, -2000.0f, 2500.0f);
    return { (lv_coord_t)lroundf(x), (lv_coord_t)lroundf(y) };
}

// ── Save/load anchor state to NVS ────────────────────────────────────────────
static void anchor_save(int n) {
    char ns[16];
    snprintf(ns, sizeof(ns), "anchor_%d", n);
    Preferences prefs;
    if (prefs.begin(ns, false)) {
        prefs.putFloat("lat",    g_state[n].anchor_lat);
        prefs.putFloat("lon",    g_state[n].anchor_lon);
        prefs.putFloat("radius", g_state[n].radius_m);
        prefs.putBool ("armed",  g_state[n].alarm_armed);
        prefs.end();
    }
}

static void anchor_load(int n) {
    g_state_loaded[n] = true;
    g_state[n].move_lat = g_state[n].move_lon = NAN;
    g_state[n].last_own_lat = g_state[n].last_own_lon = NAN;
    char ns[16];
    snprintf(ns, sizeof(ns), "anchor_%d", n);
    Preferences prefs;
    if (prefs.begin(ns, true)) {
        g_state[n].anchor_lat  = prefs.getFloat("lat",    NAN);
        g_state[n].anchor_lon  = prefs.getFloat("lon",    NAN);
        g_state[n].radius_m    = prefs.getFloat("radius", 30.0f);
        g_state[n].alarm_armed = prefs.getBool ("armed",  false);
        prefs.end();
    } else {
        g_state[n].anchor_lat  = NAN;
        g_state[n].anchor_lon  = NAN;
        g_state[n].radius_m    = 30.0f;
        g_state[n].alarm_armed = false;
    }
}

// ── Update radius label ───────────────────────────────────────────────────────
static void update_radius_lbl(int n) {
    if (!a_radius_lbl[n]) return;
    char buf[24];
    snprintf(buf, sizeof(buf), "%.0f m", g_state[n].radius_m);
    lv_label_set_text(a_radius_lbl[n], buf);
}

static void update_alarm_lbl(int n) {
    if (!a_alarm_lbl[n]) return;
    lv_label_set_text(a_alarm_lbl[n],
        g_state[n].alarm_armed ? "ALARM ON" : "ALARM OFF");
    lv_obj_set_style_bg_color(lv_obj_get_parent(a_alarm_lbl[n]),
        g_state[n].alarm_armed ? lv_color_make(180, 30, 30) : lv_color_make(40, 60, 90), 0);
}

// ── Track ────────────────────────────────────────────────────────────────────
static void track_clear(int n) {
    g_state[n].track_head    = 0;
    g_state[n].track_count   = 0;
    g_state[n].track_total   = 0;
    g_state[n].last_track_ms = 0;
    g_state[n].max_drift_m   = 0.0f;
}

// One point per TRACK_INTERVAL_MS while the anchor is set, whichever screen is up
static void track_record(int n, float lat, float lon) {
    AnchorState& st = g_state[n];
    const uint32_t now = millis();
    if (st.track_count && now - st.last_track_ms < TRACK_INTERVAL_MS) return;
    if (!st.track_lat) st.track_lat = psram_array<float>(TRACK_MAX);
    if (!st.track_lon) st.track_lon = psram_array<float>(TRACK_MAX);
    if (!st.track_lat || !st.track_lon) return;
    st.track_lat[st.track_head] = lat;
    st.track_lon[st.track_head] = lon;
    st.track_head = (st.track_head + 1) % TRACK_MAX;
    if (st.track_count < TRACK_MAX) st.track_count++;
    st.track_total++;
    st.last_track_ms = now;
}

// ── Drop Here / Anchor Set button ────────────────────────────────────────────
// Blue "Drop Here" until the anchor is set, then green "Anchor Set". A tap on
// that asks first: lifting it turns the alarm off, which a stray touch at
// night mustn't do.
static bool anchor_is_set(int n) { return !isnan(g_state[n].anchor_lat) && !isnan(g_state[n].anchor_lon); }

static void drop_btn_show(int n, const char* text, lv_color_t col) {
    lv_obj_set_style_bg_color(a_drop_btn[n], col, 0);
    lv_label_set_text(a_drop_lbl[n], text);
    lv_obj_center(a_drop_lbl[n]);
}

static void update_drop_btn(int n) {
    if (!a_drop_btn[n]) return;
    if (a_drop_timer[n]) { lv_timer_del(a_drop_timer[n]); a_drop_timer[n] = NULL; }
    a_lift_asked[n] = false;
    if (anchor_is_set(n)) drop_btn_show(n, "Anchor Set", lv_color_make(30, 140, 60));
    else                  drop_btn_show(n, "Drop Here", lv_color_make(30, 80, 150));
}

// Something else on the button for a while
static void drop_btn_message(int n, const char* text, lv_color_t col, uint32_t ms) {
    update_drop_btn(n);
    drop_btn_show(n, text, col);
    a_drop_timer[n] = lv_timer_create([](lv_timer_t* t) {
        const int s = (int)(intptr_t)t->user_data;
        a_drop_timer[s] = NULL;                     // it runs once: LVGL deletes it
        update_drop_btn(s);
    }, ms, (void*)(intptr_t)n);
    lv_timer_set_repeat_count(a_drop_timer[n], 1);
}

// ── Moving the anchor ────────────────────────────────────────────────────────
static bool anchor_moving(int n) { return !isnan(g_state[n].move_lat); }

static void update_home_btn(int n) {
    if (!a_home_btn[n]) return;
    const bool mv = anchor_moving(n);
    lv_label_set_text(a_home_lbl[n], mv ? LV_SYMBOL_OK : LV_SYMBOL_HOME);
    lv_obj_set_style_bg_color(a_home_btn[n], mv ? lv_color_make(30, 140, 60) : lv_color_make(40, 50, 75), 0);
}

static void anchor_move_end(int n) {
    g_state[n].move_lat = g_state[n].move_lon = NAN;
    update_home_btn(n);
}

static void anchor_set(int n, float lat, float lon) {
    g_state[n].anchor_lat = lat;
    g_state[n].anchor_lon = lon;
    g_state[n].max_drift_m = 0.0f;
    anchor_save(n);
    update_drop_btn(n);
    Serial.printf("[ANCHOR] s=%d anchor at %.6f,%.6f\n", n, lat, lon);
}

// Arrow pad. dir: 0 = north, 1 = west, 2 = east, 3 = south, 4 = centre button
static void dpad_press(int n, int dir) {
    AnchorState& st = g_state[n];
    const bool have_boat = !isnan(st.last_own_lat) && !isnan(st.last_own_lon);
    if (dir == 4) {
        if (anchor_moving(n)) {                                  // tick: place it
            anchor_set(n, st.move_lat, st.move_lon);
            anchor_move_end(n);
        } else if (have_boat && !anchor_is_set(n)) {             // home: set it at the boat
            track_clear(n);
            anchor_set(n, st.last_own_lat, st.last_own_lon);
        } else if (have_boat) {                                  // home: move it to the boat
            st.move_lat = st.last_own_lat;
            st.move_lon = st.last_own_lon;
            st.move_ms = millis();
            update_home_btn(n);
        }
        return;
    }
    if (!anchor_is_set(n)) return;
    if (!anchor_moving(n)) { st.move_lat = st.anchor_lat; st.move_lon = st.anchor_lon; }
    const float dlat = st.radius_m * 0.10f / 111111.0f;          // 10% of the radius a press
    const float dlon = dlat / cosf(st.move_lat * (float)DEG_TO_RAD);
    switch (dir) {
        case 0: st.move_lat += dlat; break;
        case 1: st.move_lon -= dlon; break;
        case 2: st.move_lon += dlon; break;
        case 3: st.move_lat -= dlat; break;
    }
    st.move_ms = millis();
    update_home_btn(n);
}

// ── Create ────────────────────────────────────────────────────────────────────
void anchor_display_create(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;
    if (a_created[n]) anchor_display_destroy(n);
    if (!g_map || !g_next || !g_ring) return;
    if (!g_ring->steps) g_ring->make(ALARM_RING_R);

    // The track and max drift carry on: they're recorded whether or not the
    // screen has been built.
    if (!g_state_loaded[n]) anchor_load(n);
    anchor_move_end(n);

    lv_obj_t* parent = get_screen_obj(n);
    if (!parent) return;

    lv_obj_t* bg_img = get_bg_img_obj(n);
    if (bg_img) lv_obj_add_flag(bg_img, LV_OBJ_FLAG_HIDDEN);

    // ── Full-screen black background ─────────────────────────────────────────
    a_bg[n] = lv_obj_create(parent);
    lv_obj_remove_style_all(a_bg[n]);
    lv_obj_set_size(a_bg[n], SCR_W, SCR_H);
    lv_obj_set_pos(a_bg[n], 0, 0);
    lv_obj_set_style_bg_color(a_bg[n], lv_color_black(), 0);
    lv_obj_set_style_bg_opa(a_bg[n], LV_OPA_COVER, 0);
    lv_obj_clear_flag(a_bg[n], LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(a_bg[n], LV_OBJ_FLAG_FLOATING | LV_OBJ_FLAG_GESTURE_BUBBLE);

    // ── Map area ──────────────────────────────────────────────────────────────
    a_map[n] = lv_obj_create(a_bg[n]);
    lv_obj_remove_style_all(a_map[n]);
    lv_obj_set_size(a_map[n], SCR_W, MAP_H);
    lv_obj_set_pos(a_map[n], 0, 0);
    lv_obj_set_style_bg_color(a_map[n], lv_color_make(8, 12, 20), 0);
    lv_obj_set_style_bg_opa(a_map[n], LV_OPA_COVER, 0);
    // Not clickable — swipe gestures pass through to parent screen
    lv_obj_clear_flag(a_map[n], LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(a_map[n], LV_OBJ_FLAG_GESTURE_BUBBLE);
    memset(&g_map[n], 0, sizeof(g_map[n]));
    lv_obj_add_event_cb(a_map[n], map_draw_cb, LV_EVENT_DRAW_MAIN, (void*)(intptr_t)n);

    // ── Status label — top of map area, drawn over it ────────────────────
    a_status_lbl[n] = lv_label_create(a_bg[n]);
    lv_obj_set_style_text_color(a_status_lbl[n], lv_color_make(200, 200, 200), 0);
    lv_obj_set_style_text_font(a_status_lbl[n], &inter_16, 0);
    lv_obj_set_pos(a_status_lbl[n], 6, 4);
    lv_label_set_text(a_status_lbl[n], "No GPS");

    // Depth label — top-right, only shown when a depth source is configured
    a_depth_lbl[n] = lv_label_create(a_bg[n]);
    lv_obj_set_style_text_color(a_depth_lbl[n], lv_color_make(100, 200, 255), 0);
    lv_obj_set_style_text_font(a_depth_lbl[n], &inter_16, 0);
    lv_obj_set_pos(a_depth_lbl[n], SCR_W - 120, 4);
    lv_label_set_text(a_depth_lbl[n], "");
    a_depth_lbl_used[n] = false;

    // ── Arrow pad: moves the anchor (bottom right of the map area) ───────────
    // The symbols are only in the built-in 14 px font: shown at twice the size.
    {
        const int xr = SCR_W - 4 - DPAD_BTN, xc = xr - DPAD_BTN - DPAD_GAP, xl = xc - DPAD_BTN - DPAD_GAP;
        const int yb = MAP_H - 4 - DPAD_BTN, ym = yb - DPAD_BTN - DPAD_GAP, yt = ym - DPAD_BTN - DPAD_GAP;
        struct DpadDef { int x, y, dir; const char* sym; };
        const DpadDef dp[5] = {
            { xc, yt, 0, LV_SYMBOL_UP    },
            { xl, ym, 1, LV_SYMBOL_LEFT  },
            { xr, ym, 2, LV_SYMBOL_RIGHT },
            { xc, yb, 3, LV_SYMBOL_DOWN  },
            { xc, ym, 4, LV_SYMBOL_HOME  },
        };
        for (int d = 0; d < 5; d++) {
            lv_obj_t* btn = lv_obj_create(a_bg[n]);
            lv_obj_remove_style_all(btn);
            lv_obj_set_size(btn, DPAD_BTN, DPAD_BTN);
            lv_obj_set_pos(btn, dp[d].x, dp[d].y);
            lv_obj_set_style_bg_color(btn, lv_color_make(40, 50, 75), 0);
            lv_obj_set_style_bg_color(btn, lv_color_make(80, 100, 150), LV_STATE_PRESSED);
            lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
            lv_obj_set_style_radius(btn, 8, 0);
            lv_obj_add_flag(btn, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_t* lbl = lv_label_create(btn);
            lv_label_set_text(lbl, dp[d].sym);
            lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
            lv_obj_set_style_transform_pivot_x(lbl, LV_PCT(50), 0);
            lv_obj_set_style_transform_pivot_y(lbl, LV_PCT(50), 0);
            lv_obj_set_style_transform_zoom(lbl, 512, 0);
            lv_obj_center(lbl);
            if (dp[d].dir == 4) { a_home_btn[n] = btn; a_home_lbl[n] = lbl; }
            // user_data: screen index in upper byte, direction in lower byte
            lv_obj_set_user_data(btn, (void*)(intptr_t)((n << 8) | dp[d].dir));
            lv_obj_add_event_cb(btn, [](lv_event_t* e) {
                if (lv_event_get_code(e) == LV_EVENT_PRESSED) { tap_reset_ignore_press(); return; }
                if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
                const intptr_t ud = (intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
                dpad_press((int)(ud >> 8), (int)(ud & 0xFF));
            }, LV_EVENT_ALL, NULL);
        }
        update_home_btn(n);
    }

    // ── Clear track button (bottom left of the map area) ─────────────────────
    {
        lv_obj_t* btn = lv_obj_create(a_bg[n]);
        lv_obj_remove_style_all(btn);
        lv_obj_set_size(btn, 104, 44);
        lv_obj_set_pos(btn, 6, MAP_H - 4 - 44);
        lv_obj_set_style_bg_color(btn, lv_color_make(40, 50, 75), 0);
        lv_obj_set_style_bg_color(btn, lv_color_make(80, 100, 150), LV_STATE_PRESSED);
        lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(btn, 8, 0);
        lv_obj_add_flag(btn, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_t* lbl = lv_label_create(btn);      // default font: has the bin symbol
        lv_label_set_text(lbl, LV_SYMBOL_TRASH "  Track");
        lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
        lv_obj_center(lbl);
        lv_obj_set_user_data(btn, (void*)(intptr_t)n);
        lv_obj_add_event_cb(btn, [](lv_event_t* e) {
            const int s = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
            track_clear(s);
            Serial.printf("[ANCHOR] s=%d track cleared\n", s);
        }, LV_EVENT_CLICKED, NULL);
    }

    // ── Status band (bottom STATUS_H px) ─────────────────────────────────────
    lv_obj_t* band = lv_obj_create(a_bg[n]);
    lv_obj_remove_style_all(band);
    lv_obj_set_size(band, SCR_W, STATUS_H);
    lv_obj_set_pos(band, 0, MAP_H);
    lv_obj_set_style_bg_color(band, lv_color_make(15, 15, 25), 0);
    lv_obj_set_style_bg_opa(band, LV_OPA_COVER, 0);
    lv_obj_clear_flag(band, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    // Button row: [−] radius [+]  |  [Drop Here]  |  [ALARM ON/OFF]
    // Buttons are 52×44 (± ) and 120×44 (Drop Here, Alarm)
    int by = (STATUS_H - 44) / 2;   // vertically centred in band

    // [−] button
    lv_obj_t* btn_minus = lv_obj_create(band);
    lv_obj_remove_style_all(btn_minus);
    lv_obj_set_size(btn_minus, 52, 44);
    lv_obj_set_pos(btn_minus, 6, by);
    lv_obj_set_style_bg_color(btn_minus, lv_color_make(50, 50, 70), 0);
    lv_obj_set_style_bg_opa(btn_minus, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(btn_minus, 6, 0);
    lv_obj_add_flag(btn_minus, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t* lbl_minus = lv_label_create(btn_minus);
    lv_label_set_text(lbl_minus, "-");
    lv_obj_set_style_text_color(lbl_minus, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_minus, &inter_16, 0);
    lv_obj_center(lbl_minus);

    // Radius label (between ± buttons, left cluster)
    a_radius_lbl[n] = lv_label_create(band);
    lv_obj_set_style_text_color(a_radius_lbl[n], lv_color_white(), 0);
    lv_obj_set_style_text_font(a_radius_lbl[n], &inter_16, 0);
    lv_obj_set_pos(a_radius_lbl[n], 62, by + 14);
    update_radius_lbl(n);

    // [+] button
    lv_obj_t* btn_plus = lv_obj_create(band);
    lv_obj_remove_style_all(btn_plus);
    lv_obj_set_size(btn_plus, 52, 44);
    lv_obj_set_pos(btn_plus, 118, by);
    lv_obj_set_style_bg_color(btn_plus, lv_color_make(50, 50, 70), 0);
    lv_obj_set_style_bg_opa(btn_plus, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(btn_plus, 6, 0);
    lv_obj_add_flag(btn_plus, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t* lbl_plus = lv_label_create(btn_plus);
    lv_label_set_text(lbl_plus, "+");
    lv_obj_set_style_text_color(lbl_plus, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_plus, &inter_16, 0);
    lv_obj_center(lbl_plus);

    // [Drop Here] button — horizontally centred
    lv_obj_t* btn_drop = lv_obj_create(band);
    lv_obj_remove_style_all(btn_drop);
    lv_obj_set_size(btn_drop, 120, 44);
    lv_obj_set_pos(btn_drop, SCR_W / 2 - 60, by);
    lv_obj_set_style_bg_color(btn_drop, lv_color_make(30, 80, 150), 0);
    lv_obj_set_style_bg_opa(btn_drop, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(btn_drop, 6, 0);
    lv_obj_add_flag(btn_drop, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t* lbl_drop = lv_label_create(btn_drop);
    lv_obj_set_style_text_color(lbl_drop, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_drop, &inter_16, 0);
    a_drop_btn[n] = btn_drop;
    a_drop_lbl[n] = lbl_drop;
    update_drop_btn(n);

    // [ALARM ON/OFF] button — right edge
    lv_obj_t* btn_alarm = lv_obj_create(band);
    lv_obj_remove_style_all(btn_alarm);
    lv_obj_set_size(btn_alarm, 120, 44);
    lv_obj_set_pos(btn_alarm, SCR_W - 128, by);
    lv_obj_set_style_bg_color(btn_alarm,
        g_state[n].alarm_armed ? lv_color_make(180, 30, 30) : lv_color_make(40, 60, 90), 0);
    lv_obj_set_style_bg_opa(btn_alarm, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(btn_alarm, 6, 0);
    lv_obj_add_flag(btn_alarm, LV_OBJ_FLAG_CLICKABLE);
    a_alarm_lbl[n] = lv_label_create(btn_alarm);
    lv_obj_set_style_text_color(a_alarm_lbl[n], lv_color_white(), 0);
    lv_obj_set_style_text_font(a_alarm_lbl[n], &inter_16, 0);
    update_alarm_lbl(n);
    lv_obj_center(a_alarm_lbl[n]);

    // ── Event callbacks (lambdas via user_data = screen index) ────────────────
    // [−] radius
    lv_obj_set_user_data(btn_minus, (void*)(intptr_t)n);
    lv_obj_add_event_cb(btn_minus, [](lv_event_t* e) {
        int s = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
        if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
            g_state[s].radius_m -= RADIUS_STEP_M;
            if (g_state[s].radius_m < RADIUS_MIN_M) g_state[s].radius_m = RADIUS_MIN_M;
            update_radius_lbl(s);
            anchor_save(s);
        }
    }, LV_EVENT_CLICKED, NULL);

    // [+] radius
    lv_obj_set_user_data(btn_plus, (void*)(intptr_t)n);
    lv_obj_add_event_cb(btn_plus, [](lv_event_t* e) {
        int s = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
        if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
            g_state[s].radius_m += RADIUS_STEP_M;
            if (g_state[s].radius_m > RADIUS_MAX_M) g_state[s].radius_m = RADIUS_MAX_M;
            update_radius_lbl(s);
            anchor_save(s);
        }
    }, LV_EVENT_CLICKED, NULL);

    // [Drop Here] sets the anchor at the boat; [Anchor Set], tapped twice, lifts it
    lv_obj_set_user_data(btn_drop, (void*)(intptr_t)n);
    lv_obj_add_event_cb(btn_drop, [](lv_event_t* e) {
        const int s = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
        AnchorState& st = g_state[s];
        if (!anchor_is_set(s)) {
            if (isnan(st.last_own_lat) || isnan(st.last_own_lon)) {
                drop_btn_message(s, "No GPS", lv_color_make(180, 30, 30), 1500);
                return;
            }
            track_clear(s);
            anchor_set(s, st.last_own_lat, st.last_own_lon);
        } else if (!a_lift_asked[s]) {
            drop_btn_message(s, "Lift anchor?", lv_color_make(190, 110, 0), 3000);
            a_lift_asked[s] = true;
        } else {
            st.alarm_armed = false;
            track_clear(s);
            anchor_set(s, NAN, NAN);
            anchor_move_end(s);
            update_alarm_lbl(s);
        }
    }, LV_EVENT_CLICKED, NULL);

    // [ALARM ON/OFF]
    lv_obj_set_user_data(btn_alarm, (void*)(intptr_t)n);
    lv_obj_add_event_cb(btn_alarm, [](lv_event_t* e) {
        int s = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
        if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
            g_state[s].alarm_armed = !g_state[s].alarm_armed;
            g_state[s].max_drift_m = 0.0f;
            update_alarm_lbl(s);
            anchor_save(s);
        }
    }, LV_EVENT_CLICKED, NULL);

    a_created[n] = true;
    g_force_draw[n] = true;
    Serial.printf("[ANCHOR] Created on screen %d\n", n);
}

// ── Touch handler (tap on map area → set anchor at that lat/lon) ─────────────
void anchor_display_touch(int n, int x, int y) {
    if (!a_created[n]) return;
    // Only handle taps in the map area (above status band)
    if (y >= MAP_H) return;

    float lat = g_state[n].last_own_lat;
    float lon  = g_state[n].last_own_lon;

    // If we have no GPS yet, we can't convert pixels to lat/lon
    if (isnan(lat) || isnan(lon)) {
        // Try using anchor position as reference if set
        if (isnan(g_state[n].anchor_lat)) return;
        lat = g_state[n].anchor_lat;
        lon = g_state[n].anchor_lon;
    }

    // Pixel offset from centre of map
    float px_per_m = (float)ALARM_RING_R / g_state[n].radius_m;
    float dx_px = (float)(x - CX) / UI_PX_ASPECT_X;   // x is drawn scaled (see ui.h)
    float dy_px = (float)(y - MAP_CY);

    // Convert pixel offset to metres (dy inverted: screen y increases downward = south)
    float north_m = -dy_px / px_per_m;
    float east_m  =  dx_px / px_per_m;

    // Convert metres offset from last-known position to lat/lon
    // 1 degree lat ≈ 111111 m; 1 degree lon ≈ 111111 * cos(lat) m
    // Reference: anchor centre is at "reference lat/lon" in the current view.
    // The map centre is the anchor if set, otherwise the boat.
    float ref_lat = !isnan(g_state[n].anchor_lat) ? g_state[n].anchor_lat : lat;
    float ref_lon = !isnan(g_state[n].anchor_lon) ? g_state[n].anchor_lon : lon;

    float new_lat = ref_lat + north_m / 111111.0f;
    float new_lon = ref_lon + east_m  / (111111.0f * cosf(ref_lat * (float)DEG_TO_RAD));

    g_state[n].anchor_lat  = new_lat;
    g_state[n].anchor_lon  = new_lon;
    g_state[n].max_drift_m = 0.0f;
    anchor_save(n);
    Serial.printf("[ANCHOR] s=%d tap→anchor %.6f,%.6f\n", n, new_lat, new_lon);
}

// ── Alarm ───────────────────────────────────────────────────────────────────
void anchor_alarm_begin() { g_alarm_kind = AA_NONE; g_alarm_dist = NAN; }

void anchor_alarm_check(int n, float lat, float lon, uint32_t pos_ms) {
    if (n < 0 || n >= NUM_SCREENS) return;
    AnchorState& st = g_state[n];
    // Screens are only built when first shown: after a restart the alarm
    // mustn't wait for that.
    if (!g_state_loaded[n]) anchor_load(n);

    const uint32_t now = millis();
    switch (g_gps[n].update(now, lat, lon, pos_ms)) {
        case AnchorGps::JUMPED: Serial.printf("[ANCHOR] s=%d position jumped: ignored unless it holds\n", n); break;
        case AnchorGps::MOVED:  Serial.printf("[ANCHOR] s=%d new position held: accepted\n", n); break;
        case AnchorGps::BACK:   Serial.printf("[ANCHOR] s=%d position back after a jump\n", n); break;
        default: break;
    }

    AnchorAlarmKind kind = AA_NONE;
    float dist_m = NAN;
    if (!isnan(st.anchor_lat) && !isnan(st.anchor_lon)) {
        if (!isnan(g_gps[n].lat())) {
            track_record(n, g_gps[n].lat(), g_gps[n].lon());
            dist_m = anchor_distance_m(g_gps[n].lat(), g_gps[n].lon(), st.anchor_lat, st.anchor_lon);
            if (dist_m > st.max_drift_m) st.max_drift_m = dist_m;
            if (dist_m > st.radius_m) kind = AA_OUTSIDE;
        } else if (g_gps[n].lost(now)) {
            kind = AA_NO_GPS;
        }
        if (!st.alarm_armed) kind = AA_NONE;
    }
    if (st.alarming != (kind != AA_NONE)) {
        st.alarming = kind != AA_NONE;
        if (st.alarming) Serial.printf("[ANCHOR] s=%d alarm: %s, %.1f m from the anchor, radius %.0f m\n", n,
                                       kind == AA_NO_GPS ? "no GPS" : "outside", dist_m, st.radius_m);
        else Serial.printf("[ANCHOR] s=%d alarm over\n", n);
    }
    if (g_alarm_kind == AA_NONE && kind != AA_NONE) { g_alarm_kind = kind; g_alarm_dist = dist_m; }
}

bool anchor_alarm_text(char* buf, size_t n) {
    if (g_alarm_kind == AA_NONE) return false;
    if (g_alarm_kind == AA_NO_GPS) snprintf(buf, n, "ANCHOR ALARM: NO GPS");
    else snprintf(buf, n, "ANCHOR ALARM: %.0f m", g_alarm_dist);
    return true;
}

// ── Track, as it's drawn ──────────────────────────────────────────────────────
static void track_points(const AnchorState& st, float ref_lat, float ref_lon, float px_per_m, AnchorMap& m) {
    m.np = m.split = 0;
    const int cnt = st.track_count;
    if (!st.track_lat || cnt < 2) return;
    // Every stride-th one, counted from the first ever so the same ones are
    // picked each time, and the newest
    const int stride = (cnt + TRACK_SHOW_MAX - 3) / (TRACK_SHOW_MAX - 2);
    const uint32_t first = st.track_total - cnt;
    for (int i = 0; i < cnt; i++) {
        if ((first + i) % stride != 0 && i != cnt - 1) continue;
        const int idx = (st.track_head + TRACK_MAX - cnt + i) % TRACK_MAX;
        const lv_point_t p = map_point(st.track_lat[idx], st.track_lon[idx], ref_lat, ref_lon, px_per_m);
        const bool same = m.np && p.x == m.track[m.np - 1].x && p.y == m.track[m.np - 1].y;
        if (!same && m.np < TRACK_SHOW_MAX) m.track[m.np++] = p;
        if (i < cnt - (int)TRACK_NEW_PTS) m.split = m.np - 1;
    }
}

// ── Update (called every loop tick) ─────────────────────────────────────────
void anchor_display_update(int n, float cog_deg, float sog_ms, float depth_m) {
    if (!a_created[n] || !a_map[n]) return;
    AnchorState& st = g_state[n];

    // Bad fixes left out; none if the GPS is lost (see anchor_alarm_check)
    const float own_lat = g_gps[n].lat();
    const float own_lon = g_gps[n].lon();

    // Where Drop Here puts it
    st.last_own_lat = own_lat;
    st.last_own_lon = own_lon;

    const uint32_t now = millis();
    if (anchor_moving(n) && now - st.move_ms >= ANCHOR_MOVE_CANCEL_MS) {
        Serial.printf("[ANCHOR] s=%d move cancelled\n", n);
        anchor_move_end(n);
    }

    // At most twice a second. Taps on the buttons show within half a second.
    if (!g_force_draw[n] && now - g_last_draw_ms[n] < MAP_REDRAW_MS) return;
    g_last_draw_ms[n] = now;

    const bool has_gps = !isnan(own_lat) && !isnan(own_lon);
    const bool has_anchor = anchor_is_set(n);
    float dist_m = NAN, brg_to_anchor = NAN;
    if (has_gps && has_anchor) {
        dist_m = anchor_distance_m(own_lat, own_lon, st.anchor_lat, st.anchor_lon);
        brg_to_anchor = bearing_deg(own_lat, own_lon, st.anchor_lat, st.anchor_lon);
    }

    // ── Where everything goes ─────────────────────────────────────────────────
    AnchorMap& cur = g_map[n];
    AnchorMap& next = *g_next;
    memset(&next, 0, sizeof(next));
    const float px_per_m = (float)ALARM_RING_R / st.radius_m;
    next.armed = st.alarm_armed;
    next.anchor = !has_anchor ? ANCHOR_UNSET : anchor_moving(n) ? ANCHOR_MOVING : ANCHOR_SET;
    // The anchor is at the centre, or the boat until it's set
    const float ref_lat = has_anchor ? st.anchor_lat : own_lat;
    const float ref_lon = has_anchor ? st.anchor_lon : own_lon;
    if (has_anchor) track_points(st, ref_lat, ref_lon, px_per_m, next);
    if (next.anchor == ANCHOR_MOVING) {
        next.move = map_point(st.move_lat, st.move_lon, ref_lat, ref_lon, px_per_m);
        next.flash = !cur.flash;
    }
    if (has_gps) {
        lv_point_t b = map_point(own_lat, own_lon, ref_lat, ref_lon, px_per_m);
        // Outside the map: at its edge, in the same direction
        const float dx = b.x - CX, dy = b.y - MAP_CY;
        const float over = max(fabsf(dx) / (CX - BOAT_MARGIN), fabsf(dy) / (MAP_CY - BOAT_MARGIN));
        if (over > 1.0f) { b.x = CX + (int)(dx / over); b.y = MAP_CY + (int)(dy / over); }
        // In steps of 5 degrees: at anchor the course is mostly noise
        const float cog = isnan(cog_deg) ? 0.0f : 5.0f * lroundf(cog_deg / 5.0f);
        next.boat_shown = true;
        next.boat[0] = plot_add(b, plot_polar(13.0f, cog));
        next.boat[1] = plot_add(b, plot_polar(10.6f, cog + 138.8f));
        next.boat[2] = plot_add(b, plot_polar(10.6f, cog - 138.8f));
    }

    // ── Redraw what's different ───────────────────────────────────────────────
    if (g_force_draw[n] || next.armed != cur.armed || next.anchor != cur.anchor) {
        lv_obj_invalidate(a_map[n]);
    } else {
        DirtyAreas d;
        if (next.boat_shown != cur.boat_shown || memcmp(next.boat, cur.boat, sizeof(cur.boat)) != 0) {
            if (cur.boat_shown)  d.add(cur.boat, 3, 2);
            if (next.boat_shown) d.add(next.boat, 3, 2);
        }
        if (next.np != cur.np || next.split != cur.split || memcmp(next.track, cur.track, sizeof(cur.track)) != 0) {
            // From the first point that differs to the end
            int i = 0;
            while (i < next.np && i < cur.np && next.track[i].x == cur.track[i].x && next.track[i].y == cur.track[i].y) i++;
            if (next.split != cur.split) i = min(i, min(next.split, cur.split));
            if (i > 0) i--;
            d.add(cur.track + i, cur.np - i, 3);
            d.add(next.track + i, next.np - i, 3);
        }
        if (next.anchor == ANCHOR_MOVING) {
            const bool moved = next.move.x != cur.move.x || next.move.y != cur.move.y;
            const int r = moved ? ALARM_RING_R + 2 : ANCHOR_ICON_R;   // just the flashing anchor, if not
            d.add(&cur.move, 1, r);
            if (moved) d.add(&next.move, 1, r);
        }
        d.flush(a_map[n]);
    }
    cur = next;
    g_force_draw[n] = false;

    // ── Status label ──────────────────────────────────────────────────────────
    if (!a_status_lbl[n]) return;
    char buf[80];
    if (!has_gps) {
        snprintf(buf, sizeof(buf), "No GPS");
    } else if (!has_anchor) {
        snprintf(buf, sizeof(buf), "Drop Here to set the anchor");
    } else if (anchor_moving(n)) {
        snprintf(buf, sizeof(buf), "Moving the anchor %.0fm: tick to place it",
            anchor_distance_m(st.anchor_lat, st.anchor_lon, st.move_lat, st.move_lon));
    } else {
        float brg_from = isnan(brg_to_anchor) ? 0.0f :
            fmodf(brg_to_anchor + 180.0f, 360.0f);  // bearing FROM anchor
        snprintf(buf, sizeof(buf), "%.0fm  %03d\xc2\xb0  Max:%.0fm",
            dist_m, (int)lroundf(brg_from) % 360, g_state[n].max_drift_m);
    }
    lv_label_set_text(a_status_lbl[n], buf);

    // ── Depth label ───────────────────────────────────────────────────────────
    if (a_depth_lbl[n]) {
        if (!isnan(depth_m)) {
            // Label override in slot 0; depth in the chosen units
            char dbuf[48];
            const char* l = get_custom_label(n, 0);
            String du;
            float dv = convert_unit(depth_m, String("m_depth"), du);
            snprintf(dbuf, sizeof(dbuf), "%s: %.1f%s", l[0] ? l : "D", dv, du.c_str());
            lv_label_set_text(a_depth_lbl[n], dbuf);
            a_depth_lbl_used[n] = true;
        } else if (a_depth_lbl_used[n]) {           // it has stopped
            const char* l = get_custom_label(n, 0);
            lv_label_set_text_fmt(a_depth_lbl[n], "%s: --", l[0] ? l : "D");
        }
    }
}

// ── Destroy ───────────────────────────────────────────────────────────────────
void anchor_display_destroy(int n) {
    if (!a_created[n]) return;
    if (a_bg[n]) { lv_obj_del(a_bg[n]); a_bg[n] = NULL; }
    if (a_drop_timer[n]) { lv_timer_del(a_drop_timer[n]); a_drop_timer[n] = NULL; }
    a_map[n] = NULL;
    a_drop_btn[n] = a_drop_lbl[n] = NULL;
    a_home_btn[n] = a_home_lbl[n] = NULL;
    a_status_lbl[n] = NULL;
    a_alarm_lbl[n]  = NULL;
    a_radius_lbl[n] = NULL;
    a_depth_lbl[n]  = NULL;
    a_depth_lbl_used[n] = false;
    // Track PSRAM buffers are intentionally kept across destroy/create
    // so the track survives a display type change.
    a_created[n] = false;
}
