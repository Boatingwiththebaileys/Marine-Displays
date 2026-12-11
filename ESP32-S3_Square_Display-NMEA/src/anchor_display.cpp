// anchor_display.cpp — Anchor alarm with top-down chart view
//
// Layout (480×480):
//   - Full black background
//   - Alarm circle inset at ALARM_RING_R px from centre (= 85% of half-screen)
//   - Anchor icon at centre (always)
//   - Boat arrow plotted relative to anchor using current GPS
//   - Track dots (PSRAM ring buffer, one per 5 s)
//   - Tap anywhere on map → set anchor lat/lon at tapped position
//   - [Drop Here] button → set anchor at current boat position
//   - [−] / [+] buttons → adjust alarm radius in 5 m steps
//   - [ALARM ON/OFF] toggle → arm/disarm buzzer
//   - Status bar: distance, bearing, max-drift, radius
//
// Scale: the alarm ring is always at ALARM_RING_R pixels from the screen
// centre.  1 pixel = alarm_radius_m / ALARM_RING_R  metres.

#include "anchor_display.h"
#include "screen_config_c_api.h"
#include "signalk_config.h"
#include "nmea2000_config.h"
#include "ui_Settings.h"
#include <math.h>
#include <Preferences.h>
#include <Arduino.h>

// ── UI screen object helpers ─────────────────────────────────────────────────
#include "ui.h"

// ── Constants ────────────────────────────────────────────────────────────────
#define SCR_W       480
#define SCR_H       480
#define CX          240
#define CY          240

// Alarm ring is drawn at 85% of half-screen width
#define ALARM_RING_R    204          // pixels (= 0.85 × 240)

// Boat icon is clipped to this radius (slightly outside alarm ring)
#define BOAT_CLIP_R     228          // pixels

// Bottom status/button band height
#define STATUS_H        90

// Map area height (above status band)
#define MAP_H           (SCR_H - STATUS_H)
#define MAP_CY          (MAP_H / 2)   // 206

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

// Track dot colour (fading: newer = brighter)
#define TRACK_COL       lv_color_make(100, 200, 120)        // green
#define TRACK_COL_OLD   lv_color_make( 30,  80,  50)

// Boat dot colour
#define BOAT_COL        lv_color_white()

// Anchor dot colour
#define ANCHOR_COL      lv_color_make(255, 200,  50)        // amber
#define ANCHOR_COL_OLD  lv_color_make(120,  95,  30)        // dim amber (while moving)

// Moving the anchor with the arrows: the new spot flashes until it is placed
// with the tick button. With no press for this long the move is cancelled
// and the anchor stays where it was.
#define ANCHOR_MOVE_CANCEL_MS 10000UL
#define ANCHOR_FLASH_MS       350UL

// Anchor alarm beeps this often while the boat is outside the circle
#define ANCHOR_ALARM_REPEAT_MS 5000UL

// No position for this long = GPS lost (alarm, and the message pops up)
#define ANCHOR_GPS_LOST_MS     10000UL

// Bad fixes: a new position further from the last good one than the boat
// could have moved (BAD_FIX_BASE_M + BAD_FIX_SPEED_MS x seconds since) is
// ignored, unless the fixes keep agreeing on the new place for BAD_FIX_ACCEPT_MS
// (GPSs send several fixes a second, so this is a time, not a count)
#define BAD_FIX_BASE_M         10.0f
#define BAD_FIX_SPEED_MS       5.0f      // about 10 kn
#define BAD_FIX_ACCEPT_MS      5000UL

// D-pad (bottom-right of the map)
#define DPAD_BTN        52
#define DPAD_GAP        4

// ── Per-screen LVGL objects ───────────────────────────────────────────────────
static lv_obj_t* a_bg[NUM_SCREENS];        // full-screen bg
static lv_obj_t* a_canvas[NUM_SCREENS];    // drawing canvas
static lv_color_t* a_cbuf[NUM_SCREENS];    // PSRAM canvas buffer

// Status-band label (distance, bearing, max-drift, radius)
static lv_obj_t* a_status_lbl[NUM_SCREENS];

// Depth label (top-left corner of map area)
static lv_obj_t* a_depth_lbl[NUM_SCREENS];

// Alarm toggle button label
static lv_obj_t* a_alarm_lbl[NUM_SCREENS];

// Radius label
static lv_obj_t* a_radius_lbl[NUM_SCREENS];

// Drop Here button and label (briefly green "Anchor set" after a press)
static lv_obj_t* a_drop_btn[NUM_SCREENS];
static lv_obj_t* a_drop_lbl[NUM_SCREENS];
static lv_timer_t* a_drop_timer[NUM_SCREENS];

// D-pad centre button: home when idle, tick while the anchor is being moved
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
    uint32_t last_track_ms;      // last time a track point was stored
    uint32_t last_alarm_ms;       // last time buzzer was triggered
    // Last own-boat position (for tap-to-anchor coordinate conversion)
    float   last_own_lat;
    float   last_own_lon;
    // New anchor spot while moving it with the arrows (NAN = not moving)
    float   move_lat;
    float   move_lon;
    uint32_t move_ms;            // time of the last arrow press
};

static AnchorState g_state[NUM_SCREENS];
static bool g_state_loaded[NUM_SCREENS] = {};   // anchor/radius/alarm read from NVS

// ── Own position, with bad fixes left out (shared by every anchor screen) ───
static float    g_pos_lat = NAN, g_pos_lon = NAN;   // last good position
static uint32_t g_pos_good_ms = 0;                  // when it was accepted
static uint32_t g_pos_seen_ms = 0;                  // last fix handled (its time stamp)
static bool     g_gps_ok = false;                   // a fix within ANCHOR_GPS_LOST_MS
static float    g_cand_lat = NAN, g_cand_lon = NAN; // a jump that might be real
static uint32_t g_cand_ms = 0;                     // last fix agreeing with it
static uint32_t g_cand_first_ms = 0;               // when it was first seen
static int      g_cand_count = 0;                  // 0 = no jump being watched
static uint32_t g_bad_fixes = 0;                    // ignored since start-up (for the log)

// What the alarm is doing, for the message that pops up on every screen
enum AnchorAlarmKind { AA_NONE = 0, AA_OUTSIDE, AA_NO_GPS };
static int   g_alarm_kind = AA_NONE;
static float g_alarm_dist = NAN;
static lv_obj_t* g_alarm_banner = NULL;
static lv_obj_t* g_alarm_banner_lbl = NULL;
static bool g_alarm_banner_logged = false;

// The same anchor as on the map, made of LVGL parts (for the alarm banner)
static lv_point_t g_bn_stock[2], g_bn_shank[2];
static void make_anchor_icon(lv_obj_t* parent, int x, int y, int S, lv_color_t c) {
    // Ring
    lv_obj_t* ring = lv_obj_create(parent);
    lv_obj_remove_style_all(ring);
    lv_obj_set_size(ring, 10, 10);
    lv_obj_set_pos(ring, x - 5, y - S - 1);
    lv_obj_set_style_radius(ring, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_color(ring, c, 0);
    lv_obj_set_style_border_width(ring, 2, 0);
    lv_obj_clear_flag(ring, LV_OBJ_FLAG_CLICKABLE);
    // Stock and shank
    g_bn_stock[0] = { (lv_coord_t)(x - S * 55 / 100), (lv_coord_t)(y - S + 13) };
    g_bn_stock[1] = { (lv_coord_t)(x + S * 55 / 100), (lv_coord_t)(y - S + 13) };
    g_bn_shank[0] = { (lv_coord_t)x, (lv_coord_t)(y - S + 9) };
    g_bn_shank[1] = { (lv_coord_t)x, (lv_coord_t)(y + S - 1) };
    lv_point_t* pts[2] = { g_bn_stock, g_bn_shank };
    for (int i = 0; i < 2; i++) {
        lv_obj_t* ln = lv_line_create(parent);
        lv_line_set_points(ln, pts[i], 2);
        lv_obj_set_style_line_color(ln, c, 0);
        lv_obj_set_style_line_width(ln, 3, 0);
        lv_obj_set_style_line_rounded(ln, true, 0);
        lv_obj_set_pos(ln, 0, 0);
    }
    // Arms
    int R = S * 8 / 10;
    lv_obj_t* arc = lv_arc_create(parent);
    lv_obj_remove_style_all(arc);
    lv_obj_set_size(arc, 2 * R + 3, 2 * R + 3);
    lv_obj_set_pos(arc, x - R - 1, y + S - 1 - 2 * R - 1);
    lv_arc_set_bg_angles(arc, 20, 160);
    lv_obj_set_style_arc_color(arc, c, LV_PART_MAIN);
    lv_obj_set_style_arc_width(arc, 3, LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(arc, true, LV_PART_MAIN);
    lv_obj_set_style_arc_opa(arc, LV_OPA_TRANSP, LV_PART_INDICATOR);
    lv_obj_clear_flag(arc, LV_OBJ_FLAG_CLICKABLE);
}

// ── Haversine distance (metres) ──────────────────────────────────────────────
static float haversine_m(float lat1, float lon1, float lat2, float lon2) {
    const float R = 6371000.0f;
    float dlat = (lat2 - lat1) * (float)DEG_TO_RAD;
    float dlon = (lon2 - lon1) * (float)DEG_TO_RAD;
    float a = sinf(dlat / 2) * sinf(dlat / 2) +
              cosf(lat1 * (float)DEG_TO_RAD) * cosf(lat2 * (float)DEG_TO_RAD) *
              sinf(dlon / 2) * sinf(dlon / 2);
    return R * 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
}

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

// ── Canvas helpers ───────────────────────────────────────────────────────────
static void canvas_px(lv_obj_t* cv, int x, int y, lv_color_t c) {
    if (x >= 0 && x < SCR_W && y >= 0 && y < MAP_H)
        lv_canvas_set_px_color(cv, x, y, c);
}

static void canvas_circle(lv_obj_t* cv, int cx, int cy, int r, lv_color_t c, int thickness) {
    for (int t = 0; t < thickness; t++) {
        int rr = r - t;
        if (rr <= 0) break;
        for (int i = 0; i < 720; i++) {
            float a = (i * 3.14159f * 2.0f) / 720.0f;
            canvas_px(cv, cx + (int)(rr * cosf(a)), cy + (int)(rr * sinf(a)), c);
        }
    }
}

// Draw a small filled square dot
static void canvas_dot(lv_obj_t* cv, int x, int y, int sz, lv_color_t c) {
    for (int dy = -sz; dy <= sz; dy++)
        for (int dx = -sz; dx <= sz; dx++)
            canvas_px(cv, x + dx, y + dy, c);
}

// Fill a triangle defined by three vertices
static void canvas_triangle(lv_obj_t* cv, int x0, int y0, int x1, int y1, int x2, int y2, lv_color_t c) {
    int minx = x0; if (x1 < minx) minx = x1; if (x2 < minx) minx = x2;
    int maxx = x0; if (x1 > maxx) maxx = x1; if (x2 > maxx) maxx = x2;
    int miny = y0; if (y1 < miny) miny = y1; if (y2 < miny) miny = y2;
    int maxy = y0; if (y1 > maxy) maxy = y1; if (y2 > maxy) maxy = y2;
    for (int py = miny; py <= maxy; py++) {
        for (int px = minx; px <= maxx; px++) {
            int d0 = (x1-x0)*(py-y0) - (y1-y0)*(px-x0);
            int d1 = (x2-x1)*(py-y1) - (y2-y1)*(px-x1);
            int d2 = (x0-x2)*(py-y2) - (y0-y2)*(px-x2);
            bool has_neg = (d0 < 0) || (d1 < 0) || (d2 < 0);
            bool has_pos = (d0 > 0) || (d1 > 0) || (d2 > 0);
            if (!(has_neg && has_pos)) canvas_px(cv, px, py, c);
        }
    }
}

// Draw a filled triangle (boat): tip points in direction of cog_deg (0=up=north)
static void canvas_arrow(lv_obj_t* cv, int cx, int cy, float cog_deg, lv_color_t c) {
    float fa   = (cog_deg - 90.0f) * (float)DEG_TO_RAD;
    float perp = fa + (float)M_PI_2;
    // Tip: 13px forward
    int tx = cx + (int)(13.0f * cosf(fa));
    int ty = cy + (int)(13.0f * sinf(fa));
    // Base centre: 8px back; base half-width: 7px
    float bx = cx - 8.0f * cosf(fa);
    float by = cy - 8.0f * sinf(fa);
    int lx = (int)(bx + 7.0f * cosf(perp)),  ly = (int)(by + 7.0f * sinf(perp));
    int rx = (int)(bx - 7.0f * cosf(perp)),  ry = (int)(by - 7.0f * sinf(perp));
    canvas_triangle(cv, tx, ty, lx, ly, rx, ry, c);
}

// Filled disc
static void canvas_disc(lv_obj_t* cv, int cx, int cy, int r, lv_color_t c) {
    for (int dy = -r; dy <= r; dy++)
        for (int dx = -r; dx <= r; dx++)
            if (dx * dx + dy * dy <= r * r + r) canvas_px(cv, cx + dx, cy + dy, c);
}

// Line drawn with a round pen of radius r (r=1 gives a 3 px line)
static void canvas_thick_line(lv_obj_t* cv, float x0, float y0, float x1, float y1, int r, lv_color_t c) {
    float dx = x1 - x0, dy = y1 - y0;
    int steps = (int)(fabsf(dx) > fabsf(dy) ? fabsf(dx) : fabsf(dy));
    if (steps < 1) steps = 1;
    for (int i = 0; i <= steps; i++)
        canvas_disc(cv, (int)lroundf(x0 + dx * i / steps), (int)lroundf(y0 + dy * i / steps), r, c);
}

// Anchor icon centred on (cx, cy), about 2*ANCHOR_ICON_S tall: ring, stock
// (crossbar), shank, curved arms and fluke tips
#define ANCHOR_ICON_S 18
static void canvas_anchor(lv_obj_t* cv, int cx, int cy, lv_color_t c) {
    const float S = ANCHOR_ICON_S;
    // Ring at the top
    canvas_circle(cv, cx, (int)(cy - S + 4), 5, c, 2);
    // Stock (crossbar) and shank
    canvas_thick_line(cv, cx - 0.55f * S, cy - S + 13, cx + 0.55f * S, cy - S + 13, 1, c);
    canvas_thick_line(cv, cx, cy - S + 9, cx, cy + S - 1, 1, c);
    // Arms: an arc through the bottom of the shank
    const float R = 0.8f * S;
    const float acx = cx, acy = cy + S - 1 - R;
    float px = 0, py = 0;
    for (int deg = 20; deg <= 160; deg += 4) {
        float a = deg * (float)DEG_TO_RAD;
        float x = acx + R * cosf(a), y = acy + R * sinf(a);
        if (deg > 20) canvas_thick_line(cv, px, py, x, y, 1, c);
        px = x; py = y;
    }
    // Fluke tips: small arrowheads at both ends of the arms, pointing up and out
    for (int side = -1; side <= 1; side += 2) {
        float a = (side > 0 ? 20 : 160) * (float)DEG_TO_RAD;
        int ex = (int)(acx + R * cosf(a)), ey = (int)(acy + R * sinf(a));
        canvas_triangle(cv, ex + side * 4, ey - 7, ex - side * 4, ey + 1, ex + side * 5, ey + 2, c);
    }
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

// ── Moving the anchor ────────────────────────────────────────────────────────
static bool anchor_moving(int n) { return !isnan(g_state[n].move_lat); }

static void update_home_btn(int n) {
    if (!a_home_btn[n] || !a_home_lbl[n]) return;
    bool mv = anchor_moving(n);
    lv_label_set_text(a_home_lbl[n], mv ? LV_SYMBOL_OK : LV_SYMBOL_HOME);
    lv_obj_set_style_bg_color(a_home_btn[n], mv ? lv_color_make(30, 140, 60) : lv_color_make(40, 50, 75), 0);
    lv_obj_set_style_bg_opa(a_home_btn[n], mv ? LV_OPA_COVER : LV_OPA_70, 0);
}

// Leave the anchor where it was
static void anchor_cancel_move(int n) {
    if (!anchor_moving(n)) return;
    g_state[n].move_lat = NAN;
    g_state[n].move_lon = NAN;
    update_home_btn(n);
    Serial.printf("[ANCHOR] s=%d move cancelled\n", n);
}

// Put the anchor at the new spot
static void anchor_place(int n) {
    if (!anchor_moving(n)) return;
    g_state[n].anchor_lat  = g_state[n].move_lat;
    g_state[n].anchor_lon  = g_state[n].move_lon;
    g_state[n].move_lat    = NAN;
    g_state[n].move_lon    = NAN;
    g_state[n].max_drift_m = 0.0f;
    anchor_save(n);
    update_home_btn(n);
    Serial.printf("[ANCHOR] s=%d moved to %.6f,%.6f\n", n, g_state[n].anchor_lat, g_state[n].anchor_lon);
}

// ── Drop Here feedback ───────────────────────────────────────────────────────
#define DROP_FEEDBACK_MS 1500
static void drop_feedback_end(lv_timer_t* t) {
    int n = (int)(intptr_t)t->user_data;
    a_drop_timer[n] = NULL;
    if (!a_drop_btn[n] || !a_drop_lbl[n]) return;
    lv_obj_set_style_bg_color(a_drop_btn[n], lv_color_make(30, 80, 150), 0);
    lv_label_set_text(a_drop_lbl[n], "Drop Here");
    lv_obj_center(a_drop_lbl[n]);
}

// Green "Anchor set", or red "No GPS", for DROP_FEEDBACK_MS
static void drop_feedback(int n, bool ok) {
    if (!a_drop_btn[n] || !a_drop_lbl[n]) return;
    lv_obj_set_style_bg_color(a_drop_btn[n], ok ? lv_color_make(30, 140, 60) : lv_color_make(180, 30, 30), 0);
    lv_label_set_text(a_drop_lbl[n], ok ? "Anchor set" : "No GPS");
    lv_obj_center(a_drop_lbl[n]);
    if (a_drop_timer[n]) lv_timer_del(a_drop_timer[n]);
    a_drop_timer[n] = lv_timer_create(drop_feedback_end, DROP_FEEDBACK_MS, (void*)(intptr_t)n);
    lv_timer_set_repeat_count(a_drop_timer[n], 1);
}

// ── Create ────────────────────────────────────────────────────────────────────
void anchor_display_create(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;
    if (a_created[n]) anchor_display_destroy(n);

    // Init state
    if (!g_state[n].track_lat) {
        g_state[n].track_lat = (float*)heap_caps_malloc(
            TRACK_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        g_state[n].track_lon = (float*)heap_caps_malloc(
            TRACK_MAX * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!g_state[n].track_lat || !g_state[n].track_lon) {
            Serial.printf("[ANCHOR] PSRAM alloc failed for screen %d\n", n);
        }
    }
    g_state[n].track_head     = 0;
    g_state[n].track_count    = 0;
    g_state[n].last_track_ms  = 0;
    g_state[n].max_drift_m    = 0.0f;
    g_state[n].last_own_lat   = NAN;
    g_state[n].last_own_lon   = NAN;
    g_state[n].move_lat       = NAN;
    g_state[n].move_lon       = NAN;
    anchor_load(n);
    g_state_loaded[n] = true;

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

    // ── Canvas for map area ───────────────────────────────────────────────────
    size_t buf_sz = (size_t)SCR_W * MAP_H * sizeof(lv_color_t);
    a_cbuf[n] = (lv_color_t*)heap_caps_malloc(buf_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!a_cbuf[n]) {
        Serial.printf("[ANCHOR] canvas PSRAM alloc failed s=%d\n", n);
        return;
    }
    a_canvas[n] = lv_canvas_create(a_bg[n]);
    lv_canvas_set_buffer(a_canvas[n], a_cbuf[n], SCR_W, MAP_H, LV_IMG_CF_TRUE_COLOR);
    lv_obj_set_pos(a_canvas[n], 0, 0);
    lv_canvas_fill_bg(a_canvas[n], lv_color_black(), LV_OPA_COVER);
    // Canvas is NOT clickable — swipe gestures pass through to parent screen
    lv_obj_add_flag(a_canvas[n], LV_OBJ_FLAG_GESTURE_BUBBLE);

    // ── Status label — top of map area, drawn over canvas ────────────────────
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

    // ── D-pad: anchor nudge buttons (bottom-right of map area) ───────────────
    // Each arrow press moves the new anchor spot by 10% of the alarm radius.
    // The view stays on the current anchor and the new spot flashes; the
    // centre button (a tick while moving) places it. With no press for
    // ANCHOR_MOVE_CANCEL_MS the move is cancelled. When not moving, the centre
    // button (home) starts a move to the boat's position.
    // Symbols are from the built-in 14 px font, shown at twice the size.
    {
        const int xr = SCR_W - 4 - DPAD_BTN;                 // right column
        const int xc = xr - DPAD_BTN - DPAD_GAP;             // centre column
        const int xl = xc - DPAD_BTN - DPAD_GAP;             // left column
        const int yb = MAP_H - 4 - DPAD_BTN;                 // bottom row
        const int ym = yb - DPAD_BTN - DPAD_GAP;             // middle row
        const int yt = ym - DPAD_BTN - DPAD_GAP;             // top row
        struct DpadDef { int x, y, dir; const char* sym; };
        const DpadDef dp[5] = {
            { xc, yt, 0, LV_SYMBOL_UP    },   // North
            { xl, ym, 1, LV_SYMBOL_LEFT  },   // West
            { xr, ym, 2, LV_SYMBOL_RIGHT },   // East
            { xc, yb, 3, LV_SYMBOL_DOWN  },   // South
            { xc, ym, 4, LV_SYMBOL_HOME  },   // Home (boat) / tick (place)
        };
        for (int d = 0; d < 5; d++) {
            lv_obj_t* btn = lv_obj_create(a_bg[n]);
            lv_obj_remove_style_all(btn);
            lv_obj_set_size(btn, DPAD_BTN, DPAD_BTN);
            lv_obj_set_pos(btn, dp[d].x, dp[d].y);
            lv_obj_set_style_bg_color(btn, lv_color_make(40, 50, 75), 0);
            lv_obj_set_style_bg_opa(btn, LV_OPA_70, 0);
            lv_obj_set_style_bg_color(btn, lv_color_make(80, 100, 150), LV_STATE_PRESSED);
            lv_obj_set_style_radius(btn, 8, 0);
            lv_obj_add_flag(btn, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_t* lbl = lv_label_create(btn);
            lv_label_set_text(lbl, dp[d].sym);
            lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
            lv_obj_set_style_transform_pivot_x(lbl, LV_PCT(50), 0);
            lv_obj_set_style_transform_pivot_y(lbl, LV_PCT(50), 0);
            lv_obj_set_style_transform_zoom(lbl, 512, 0);   // 2x
            lv_obj_center(lbl);
            if (dp[d].dir == 4) { a_home_btn[n] = btn; a_home_lbl[n] = lbl; }
            // user_data: screen index in upper byte, direction in lower byte
            lv_obj_set_user_data(btn, (void*)(intptr_t)((n << 8) | dp[d].dir));
            lv_obj_add_event_cb(btn, [](lv_event_t* e) {
                if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
                intptr_t ud = (intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
                int s   = (int)(ud >> 8);
                int dir = (int)(ud & 0xFF);
                AnchorState& st = g_state[s];
                if (dir == 4) {
                    if (anchor_moving(s)) { anchor_place(s); return; }   // tick
                    if (isnan(st.last_own_lat) || isnan(st.last_own_lon)) return;
                    if (isnan(st.anchor_lat) || isnan(st.anchor_lon)) {
                        // No anchor yet: set it at the boat straight away
                        st.anchor_lat = st.last_own_lat;
                        st.anchor_lon = st.last_own_lon;
                        st.max_drift_m = 0.0f;
                        anchor_save(s);
                        return;
                    }
                    st.move_lat = st.last_own_lat;
                    st.move_lon = st.last_own_lon;
                    st.move_ms  = millis();
                    update_home_btn(s);
                    return;
                }
                if (isnan(st.anchor_lat) || isnan(st.anchor_lon)) return;
                if (!anchor_moving(s)) { st.move_lat = st.anchor_lat; st.move_lon = st.anchor_lon; }
                float step_m = st.radius_m * 0.10f;
                float dlat = step_m / 111111.0f;
                float dlon = step_m / (111111.0f * cosf(st.move_lat * (float)DEG_TO_RAD));
                switch (dir) {
                    case 0: st.move_lat += dlat; break;  // North
                    case 1: st.move_lon -= dlon; break;  // West
                    case 2: st.move_lon += dlon; break;  // East
                    case 3: st.move_lat -= dlat; break;  // South
                }
                st.move_ms = millis();
                update_home_btn(s);
            }, LV_EVENT_CLICKED, NULL);
        }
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
    lv_obj_set_style_bg_color(btn_minus, lv_color_make(110, 150, 220), LV_STATE_PRESSED);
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
    lv_obj_set_style_bg_color(btn_plus, lv_color_make(110, 150, 220), LV_STATE_PRESSED);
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
    lv_obj_set_style_bg_color(btn_drop, lv_color_make(110, 150, 220), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(btn_drop, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(btn_drop, 6, 0);
    lv_obj_add_flag(btn_drop, LV_OBJ_FLAG_CLICKABLE);
    a_drop_btn[n] = btn_drop;
    lv_obj_t* lbl_drop = lv_label_create(btn_drop);
    a_drop_lbl[n] = lbl_drop;
    lv_label_set_text(lbl_drop, "Drop Here");
    lv_obj_set_style_text_color(lbl_drop, lv_color_white(), 0);
    lv_obj_set_style_text_font(lbl_drop, &inter_16, 0);
    lv_obj_center(lbl_drop);

    // [ALARM ON/OFF] button — right edge
    lv_obj_t* btn_alarm = lv_obj_create(band);
    lv_obj_remove_style_all(btn_alarm);
    lv_obj_set_size(btn_alarm, 120, 44);
    lv_obj_set_pos(btn_alarm, SCR_W - 128, by);
    lv_obj_set_style_bg_color(btn_alarm,
        g_state[n].alarm_armed ? lv_color_make(180, 30, 30) : lv_color_make(40, 60, 90), 0);
    lv_obj_set_style_bg_opa(btn_alarm, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(btn_alarm, lv_color_make(110, 150, 220), LV_STATE_PRESSED);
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

    // [Drop Here]
    lv_obj_set_user_data(btn_drop, (void*)(intptr_t)n);
    lv_obj_add_event_cb(btn_drop, [](lv_event_t* e) {
        int s = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
        if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
            float lat = g_state[s].last_own_lat;
            float lon = g_state[s].last_own_lon;
            if (!isnan(lat) && !isnan(lon)) {
                g_state[s].move_lat    = NAN;     // Drop Here replaces any move
                g_state[s].move_lon    = NAN;
                update_home_btn(s);
                g_state[s].anchor_lat  = lat;
                g_state[s].anchor_lon  = lon;
                g_state[s].max_drift_m = 0.0f;
                anchor_save(s);
                drop_feedback(s, true);
                Serial.printf("[ANCHOR] s=%d dropped at %.6f,%.6f\n", s, lat, lon);
            } else {
                drop_feedback(s, false);
            }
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
    float dx_px = (float)(x - CX);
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

// ── Own position ─────────────────────────────────────────────────────────────
// Called every 100 ms with the latest position and when it arrived (millis,
// 0 = never). Leaves out fixes that jump further than the boat could move.
void anchor_gps_update(float lat, float lon, uint32_t pos_ms) {
    uint32_t now = millis();
    g_gps_ok = pos_ms != 0 && !isnan(lat) && !isnan(lon) && (now - pos_ms) < ANCHOR_GPS_LOST_MS;
    if (!g_gps_ok || pos_ms == g_pos_seen_ms) return;   // nothing new
    g_pos_seen_ms = pos_ms;
    if (isnan(g_pos_lat)) {                              // first fix
        g_pos_lat = lat; g_pos_lon = lon; g_pos_good_ms = now; g_cand_count = 0;
        return;
    }
    float d = haversine_m(g_pos_lat, g_pos_lon, lat, lon);
    float allowed = BAD_FIX_BASE_M + BAD_FIX_SPEED_MS * (float)(now - g_pos_good_ms) / 1000.0f;
    if (d <= allowed) {
        if (g_cand_count) Serial.printf("[ANCHOR] position back after a jump\n");
        g_pos_lat = lat; g_pos_lon = lon; g_pos_good_ms = now; g_cand_count = 0;
        return;
    }
    // Too far: ignore it, and take the new place only if the fixes keep
    // agreeing on it for BAD_FIX_ACCEPT_MS
    float dc = g_cand_count ? haversine_m(g_cand_lat, g_cand_lon, lat, lon) : 1e9f;
    float allowed_c = BAD_FIX_BASE_M + BAD_FIX_SPEED_MS * (float)(now - g_cand_ms) / 1000.0f;
    if (g_cand_count && dc <= allowed_c) {
        g_cand_count++;
    } else {
        g_cand_count = 1;
        g_cand_first_ms = now;
        g_bad_fixes++;
        Serial.printf("[ANCHOR] position jumped %.0f m - ignored unless it holds for %lu s (%lu so far)\n",
                      d, (unsigned long)(BAD_FIX_ACCEPT_MS / 1000), (unsigned long)g_bad_fixes);
    }
    g_cand_lat = lat; g_cand_lon = lon; g_cand_ms = now;
    if (now - g_cand_first_ms >= BAD_FIX_ACCEPT_MS) {
        g_pos_lat = lat; g_pos_lon = lon; g_pos_good_ms = now; g_cand_count = 0;
        Serial.printf("[ANCHOR] position moved %.0f m (held for %lu s)\n", d, (unsigned long)(BAD_FIX_ACCEPT_MS / 1000));
    }
}

// ── Alarm (every anchor screen, shown or not) ───────────────────────────────
// Beeps every ANCHOR_ALARM_REPEAT_MS while outside the circle, or with no
// GPS. ALARM ON is enough; it doesn't depend on the Buzzer setting.
void anchor_alarm_check(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;
    AnchorState& st = g_state[n];
    if (!g_state_loaded[n]) {
        // Screen not built yet (never shown since start-up): read its settings
        st.move_lat = NAN;
        st.move_lon = NAN;
        st.last_own_lat = NAN;
        st.last_own_lon = NAN;
        anchor_load(n);
        g_state_loaded[n] = true;
    }
    bool has_anchor = !isnan(st.anchor_lat) && !isnan(st.anchor_lon);
    if (!st.alarm_armed || !has_anchor) { st.last_alarm_ms = 0; return; }
    int kind = AA_NONE;
    float dist_m = NAN;
    if (!g_gps_ok) {
        kind = AA_NO_GPS;
    } else {
        dist_m = haversine_m(g_pos_lat, g_pos_lon, st.anchor_lat, st.anchor_lon);
        if (dist_m > st.max_drift_m) st.max_drift_m = dist_m;
        if (dist_m > st.radius_m) kind = AA_OUTSIDE;
    }
    if (kind == AA_NONE) {
        if (st.last_alarm_ms) Serial.printf("[ANCHOR] t=%lu s=%d alarm stopped\n", (unsigned long)millis(), n);
        st.last_alarm_ms = 0;   // beep straight away next time
        return;
    }
    // The message shows the first screen that is alarming
    if (g_alarm_kind == AA_NONE) { g_alarm_kind = kind; g_alarm_dist = dist_m; }
    uint32_t now_ms = millis();
    if (st.last_alarm_ms == 0 || now_ms - st.last_alarm_ms >= ANCHOR_ALARM_REPEAT_MS) {
        if (st.last_alarm_ms == 0)
            Serial.printf("[ANCHOR] t=%lu s=%d alarm started: %s %.1f m, radius %.0f m\n", (unsigned long)now_ms, n,
                          kind == AA_NO_GPS ? "no GPS" : "outside", dist_m, st.radius_m);
        st.last_alarm_ms = now_ms ? now_ms : 1;
        trigger_buzzer_alarm();
    }
}

void anchor_alarm_begin() { g_alarm_kind = AA_NONE; g_alarm_dist = NAN; }

// The alarm message, on top of whichever screen is showing. Touches pass
// through it, so the screens can still be swiped and ALARM OFF pressed.
void anchor_alarm_banner_update() {
    if (g_alarm_kind == AA_NONE) {
        if (g_alarm_banner) lv_obj_add_flag(g_alarm_banner, LV_OBJ_FLAG_HIDDEN);
        g_alarm_banner_logged = false;
        return;
    }
    if (!g_alarm_banner) {
        g_alarm_banner = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(g_alarm_banner);
        lv_obj_set_size(g_alarm_banner, 420, 64);
        lv_obj_align(g_alarm_banner, LV_ALIGN_TOP_MID, 0, 34);
        lv_obj_set_style_bg_color(g_alarm_banner, lv_color_make(190, 20, 20), 0);
        lv_obj_set_style_bg_opa(g_alarm_banner, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(g_alarm_banner, 10, 0);
        lv_obj_set_style_border_color(g_alarm_banner, lv_color_white(), 0);
        lv_obj_set_style_border_width(g_alarm_banner, 2, 0);
        lv_obj_clear_flag(g_alarm_banner, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
        make_anchor_icon(g_alarm_banner, 34, 32, 18, lv_color_white());
        g_alarm_banner_lbl = lv_label_create(g_alarm_banner);
        lv_obj_set_style_text_color(g_alarm_banner_lbl, lv_color_white(), 0);
        lv_obj_set_style_text_font(g_alarm_banner_lbl, &inter_24, 0);
        lv_obj_set_style_text_align(g_alarm_banner_lbl, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_center(g_alarm_banner_lbl);
    }
    char buf[48];
    if (g_alarm_kind == AA_NO_GPS) snprintf(buf, sizeof(buf), "ANCHOR ALARM: NO GPS");
    else snprintf(buf, sizeof(buf), "ANCHOR ALARM: %.0f m", g_alarm_dist);
    lv_label_set_text(g_alarm_banner_lbl, buf);
    lv_obj_align(g_alarm_banner_lbl, LV_ALIGN_CENTER, 24, 0);   // right of the anchor
    // Flash: solid for 700 ms, dim for 300 ms
    lv_obj_set_style_bg_opa(g_alarm_banner, (millis() % 1000) < 700 ? LV_OPA_COVER : LV_OPA_60, 0);
    if (lv_obj_has_flag(g_alarm_banner, LV_OBJ_FLAG_HIDDEN) || !g_alarm_banner_logged) {
        Serial.printf("[ANCHOR] t=%lu banner shown: %s\n", (unsigned long)millis(), buf);
        g_alarm_banner_logged = true;
    }
    lv_obj_clear_flag(g_alarm_banner, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(g_alarm_banner);
}

// ── Update (called every loop tick) ─────────────────────────────────────────
void anchor_display_update(int n, float own_lat, float own_lon,
                           float cog_deg, float sog_ms, float depth_m) {
    if (!a_created[n] || !a_canvas[n]) return;

    // Use the position with bad fixes left out; none if the GPS is lost
    own_lat = g_gps_ok ? g_pos_lat : NAN;
    own_lon = g_gps_ok ? g_pos_lon : NAN;

    // Store own position for tap-to-anchor conversion
    g_state[n].last_own_lat = own_lat;
    g_state[n].last_own_lon = own_lon;

    // Accumulate track point
    uint32_t now = millis();
    bool has_gps = (!isnan(own_lat) && !isnan(own_lon));
    if (has_gps && (now - g_state[n].last_track_ms >= TRACK_INTERVAL_MS)) {
        if (g_state[n].track_lat && g_state[n].track_lon) {
            g_state[n].track_lat[g_state[n].track_head] = own_lat;
            g_state[n].track_lon[g_state[n].track_head] = own_lon;
            g_state[n].track_head = (g_state[n].track_head + 1) % TRACK_MAX;
            if (g_state[n].track_count < TRACK_MAX) g_state[n].track_count++;
        }
        g_state[n].last_track_ms = now;
    }

    // A move with the arrows that is left without the tick is cancelled
    if (anchor_moving(n) && now - g_state[n].move_ms >= ANCHOR_MOVE_CANCEL_MS) anchor_cancel_move(n);

    // Anchor state
    bool has_anchor = !isnan(g_state[n].anchor_lat) && !isnan(g_state[n].anchor_lon);
    float dist_m = NAN, brg_to_anchor = NAN;
    if (has_gps && has_anchor) {
        dist_m = haversine_m(own_lat, own_lon, g_state[n].anchor_lat, g_state[n].anchor_lon);
        brg_to_anchor = bearing_deg(own_lat, own_lon, g_state[n].anchor_lat, g_state[n].anchor_lon);
        if (dist_m > g_state[n].max_drift_m) g_state[n].max_drift_m = dist_m;

    }

    // ── Redraw canvas ────────────────────────────────────────────────────────
    lv_canvas_fill_bg(a_canvas[n], lv_color_make(8, 12, 20), LV_OPA_COVER);

    // Scale: ALARM_RING_R pixels = radius_m metres
    float px_per_m = (float)ALARM_RING_R / g_state[n].radius_m;

    // Reference point for drawing (anchor if set, else boat)
    float ref_lat = has_anchor ? g_state[n].anchor_lat : (has_gps ? own_lat : 0.0f);
    float ref_lon = has_anchor ? g_state[n].anchor_lon : (has_gps ? own_lon : 0.0f);

    // ── Draw track dots ───────────────────────────────────────────────────────
    if (g_state[n].track_lat && g_state[n].track_count > 0) {
        uint16_t cnt = g_state[n].track_count;
        uint16_t head = g_state[n].track_head;
        for (uint16_t i = 0; i < cnt; i++) {
            // Oldest first (i=0 oldest when cnt==TRACK_MAX)
            uint16_t idx = (head + TRACK_MAX - cnt + i) % TRACK_MAX;
            float tlat = g_state[n].track_lat[idx];
            float tlon = g_state[n].track_lon[idx];
            // Offset from reference in metres
            float north = (tlat - ref_lat) * 111111.0f;
            float east  = (tlon - ref_lon) * 111111.0f * cosf(ref_lat * (float)DEG_TO_RAD);
            int tx = CX  + (int)(east  * px_per_m);
            int ty = MAP_CY - (int)(north * px_per_m);   // north = up = negative screen y
            // Fade colour: newer = brighter
            float frac = (float)i / (float)(cnt > 1 ? cnt - 1 : 1);
            uint8_t r = (uint8_t)(30  + frac * 70);
            uint8_t g2= (uint8_t)(80  + frac * 120);
            uint8_t b = (uint8_t)(50  + frac * 30);
            canvas_dot(a_canvas[n], tx, ty, 1, lv_color_make(r, g2, b));
        }
    }

    // ── Draw alarm ring ───────────────────────────────────────────────────────
    lv_color_t ring_col = g_state[n].alarm_armed ? ALARM_COL_ARMED : ALARM_COL_DISARMED;
    canvas_circle(a_canvas[n], CX, MAP_CY, ALARM_RING_R, ring_col, 2);

    // ── Draw anchor icon at centre ────────────────────────────────────────────
    if (has_anchor && anchor_moving(n)) {
        // Current anchor dimmed; the new spot flashes, with its alarm circle
        canvas_anchor(a_canvas[n], CX, MAP_CY, ANCHOR_COL_OLD);
        float north = (g_state[n].move_lat - ref_lat) * 111111.0f;
        float east  = (g_state[n].move_lon - ref_lon) * 111111.0f * cosf(ref_lat * (float)DEG_TO_RAD);
        int mx = CX + (int)(east * px_per_m);
        int my = MAP_CY - (int)(north * px_per_m);
        canvas_circle(a_canvas[n], mx, my, ALARM_RING_R, ANCHOR_COL_OLD, 1);
        if ((now / ANCHOR_FLASH_MS) % 2 == 0) {
            canvas_anchor(a_canvas[n], mx, my, ANCHOR_COL);
            canvas_circle(a_canvas[n], mx, my, 26, ANCHOR_COL, 2);
        }
    } else if (has_anchor) {
        canvas_anchor(a_canvas[n], CX, MAP_CY, ANCHOR_COL);
    } else {
        // Show a crosshair until anchor is set
        for (int i = -12; i <= 12; i++) {
            canvas_px(a_canvas[n], CX + i, MAP_CY, lv_color_make(100, 100, 100));
            canvas_px(a_canvas[n], CX, MAP_CY + i, lv_color_make(100, 100, 100));
        }
    }

    // ── Draw boat icon ────────────────────────────────────────────────────────
    if (has_gps && has_anchor) {
        float north = (own_lat - ref_lat) * 111111.0f;
        float east  = (own_lon - ref_lon) * 111111.0f * cosf(ref_lat * (float)DEG_TO_RAD);
        int bx2 = CX  + (int)(east  * px_per_m);
        int by2 = MAP_CY - (int)(north * px_per_m);
        // Clamp to BOAT_CLIP_R from map centre
        float d = sqrtf((float)((bx2 - CX) * (bx2 - CX) + (by2 - MAP_CY) * (by2 - MAP_CY)));
        if (d > BOAT_CLIP_R) {
            bx2 = CX  + (int)((bx2 - CX)  * BOAT_CLIP_R / d);
            by2 = MAP_CY + (int)((by2 - MAP_CY) * BOAT_CLIP_R / d);
        }
        float cog = isnan(cog_deg) ? 0.0f : cog_deg;
        canvas_arrow(a_canvas[n], bx2, by2, cog, BOAT_COL);
    }

    lv_obj_invalidate(a_canvas[n]);

    // ── Status label ──────────────────────────────────────────────────────────
    if (!a_status_lbl[n]) return;
    char buf[80];
    if (!has_gps) {
        snprintf(buf, sizeof(buf), "No GPS position");
    } else if (!has_anchor) {
        snprintf(buf, sizeof(buf), "Drop Here to set anchor");
    } else if (anchor_moving(n)) {
        float mv = haversine_m(g_state[n].anchor_lat, g_state[n].anchor_lon,
                               g_state[n].move_lat, g_state[n].move_lon);
        snprintf(buf, sizeof(buf), "Moving anchor %.0fm - green button to place", mv);
    } else {
        float brg_from = isnan(brg_to_anchor) ? 0.0f :
            fmodf(brg_to_anchor + 180.0f, 360.0f);  // bearing FROM anchor
        snprintf(buf, sizeof(buf), "%.0fm  %.0f\xc2\xb0  Max:%.0fm",
            dist_m, brg_from, g_state[n].max_drift_m);
    }
    lv_label_set_text(a_status_lbl[n], buf);

    // ── Depth label ───────────────────────────────────────────────────────────
    if (a_depth_lbl[n]) {
        if (!isnan(depth_m)) {
            char dbuf[32];
            snprintf(dbuf, sizeof(dbuf), "D: %.1fm", depth_m);
            lv_label_set_text(a_depth_lbl[n], dbuf);
            a_depth_lbl_used[n] = true;
        } else if (!a_depth_lbl_used[n]) {
            lv_label_set_text(a_depth_lbl[n], "");
        }
    }
}

// ── Destroy ───────────────────────────────────────────────────────────────────
void anchor_display_destroy(int n) {
    if (!a_created[n]) return;
    if (a_bg[n]) { lv_obj_del(a_bg[n]); a_bg[n] = NULL; }
    if (a_cbuf[n]) { heap_caps_free(a_cbuf[n]); a_cbuf[n] = NULL; }
    a_canvas[n] = NULL;
    a_status_lbl[n] = NULL;
    a_alarm_lbl[n]  = NULL;
    a_radius_lbl[n] = NULL;
    a_home_btn[n]   = NULL;
    a_home_lbl[n]   = NULL;
    if (a_drop_timer[n]) { lv_timer_del(a_drop_timer[n]); a_drop_timer[n] = NULL; }
    a_drop_btn[n]   = NULL;
    a_drop_lbl[n]   = NULL;
    a_depth_lbl[n]  = NULL;
    a_depth_lbl_used[n] = false;
    // Track PSRAM buffers are intentionally kept across destroy/create
    // so the track survives a display type change.
    a_created[n] = false;
}
