// anchor_display.cpp — Anchor alarm with top-down chart view
//
// Layout (480×480):
//   - Full black background
//   - Alarm circle inset at ALARM_RING_R px from centre (= 85% of half-screen)
//   - Anchor icon at centre (always)
//   - Boat arrow plotted relative to anchor using current GPS
//   - Track (PSRAM ring buffer, one point per 5 s) drawn as two lines
//
// The map is built from LVGL objects (circle, anchor, boat, track lines)
// that are only changed when what they show changes, so LVGL redraws just
// those areas. (It used to redraw a full 480x390 canvas, 366 KB of PSRAM,
// every 100 ms and send the whole area to the panel each time.)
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
#include <limits.h>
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
static lv_obj_t* a_map[NUM_SCREENS];       // map area (objects below are its children)
static lv_obj_t* a_ring[NUM_SCREENS];      // alarm circle
static lv_obj_t* a_move_ring[NUM_SCREENS]; // new alarm circle while moving the anchor
static lv_obj_t* a_move_halo[NUM_SCREENS]; // ring round the flashing new anchor
static lv_obj_t* a_anchor_icon[NUM_SCREENS];
static lv_obj_t* a_move_icon[NUM_SCREENS]; // flashing new anchor
static lv_obj_t* a_boat[NUM_SCREENS];      // small canvas with the boat arrow
static lv_color_t* a_boat_buf[NUM_SCREENS];
static lv_obj_t* a_track_old[NUM_SCREENS]; // track: older part, dim
static lv_obj_t* a_track_new[NUM_SCREENS]; // track: last TRACK_NEW_MS, bright
static lv_point_t* a_track_pts[NUM_SCREENS];   // PSRAM, TRACK_SHOW_MAX points

// What the map shows now, so objects are only changed when it changes
struct AnchorView {
    float    ref_lat, ref_lon, radius;   // view the track points were made for
    uint16_t track_head, track_count;
    int      boat_x, boat_y, boat_cog;   // boat_cog in 5 degree steps, -1 = hidden
    int      move_x, move_y;             // INT_MIN = not moving
    int      flash;                      // -1 = not flashing
    int      armed;                      // ring colour shown
    int      anchor_mode;                // 0 none, 1 anchor, 2 anchor dimmed (moving)
    char     status[80];
    char     depth[32];
};
static AnchorView a_view[NUM_SCREENS];

// Track drawing: at most this many points (older points are thinned out);
// the last TRACK_NEW_MS of it is drawn brighter
#define TRACK_SHOW_MAX   300
#define TRACK_NEW_MS     600000UL
#define TRACK_COL_LINE_OLD lv_color_make( 40, 110,  65)
#define TRACK_COL_LINE_NEW lv_color_make(100, 210, 120)
#define BOAT_SZ          32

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
static lv_obj_t* a_clear_btn[NUM_SCREENS];  // clear the track
static lv_obj_t* a_clear_lbl[NUM_SCREENS];
static lv_timer_t* a_clear_timer[NUM_SCREENS];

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

// ── Anchor icon (map and alarm banner), made of LVGL parts ──────────────────
// About 2*ANCHOR_ICON_S tall: ring, stock (crossbar), shank, curved arms and
// fluke tips. The parts are children of one small object, so the icon is
// moved or recoloured as a whole.
#define ANCHOR_ICON_S 18
#define ICON_W (2 * ANCHOR_ICON_S + 12)
#define ICON_H (2 * ANCHOR_ICON_S + 8)
static lv_point_t g_icon_stock[2], g_icon_shank[2], g_icon_fluke[2][2];
static bool g_icon_pts_ready = false;

static void icon_points_init() {
    if (g_icon_pts_ready) return;
    const int S = ANCHOR_ICON_S, cx = ICON_W / 2, cy = ICON_H / 2;
    const int R = S * 8 / 10, acy = cy + S - 1 - R;
    g_icon_stock[0] = { (lv_coord_t)(cx - S * 55 / 100), (lv_coord_t)(cy - S + 13) };
    g_icon_stock[1] = { (lv_coord_t)(cx + S * 55 / 100), (lv_coord_t)(cy - S + 13) };
    g_icon_shank[0] = { (lv_coord_t)cx, (lv_coord_t)(cy - S + 9) };
    g_icon_shank[1] = { (lv_coord_t)cx, (lv_coord_t)(cy + S - 1) };
    for (int i = 0; i < 2; i++) {
        int side = i ? 1 : -1;
        float a = (side > 0 ? 20 : 160) * (float)DEG_TO_RAD;
        int ex = cx + (int)lroundf(R * cosf(a)), ey = acy + (int)lroundf(R * sinf(a));
        g_icon_fluke[i][0] = { (lv_coord_t)ex, (lv_coord_t)ey };
        g_icon_fluke[i][1] = { (lv_coord_t)(ex + side * 5), (lv_coord_t)(ey - 6) };
    }
    g_icon_pts_ready = true;
}

static lv_obj_t* make_anchor_icon(lv_obj_t* parent, lv_color_t c) {
    icon_points_init();
    const int S = ANCHOR_ICON_S, cx = ICON_W / 2, cy = ICON_H / 2;
    const int R = S * 8 / 10, acy = cy + S - 1 - R;
    lv_obj_t* box = lv_obj_create(parent);
    lv_obj_remove_style_all(box);
    lv_obj_set_size(box, ICON_W, ICON_H);
    lv_obj_clear_flag(box, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    // Ring
    lv_obj_t* ring = lv_obj_create(box);
    lv_obj_remove_style_all(ring);
    lv_obj_set_size(ring, 10, 10);
    lv_obj_set_pos(ring, cx - 5, cy - S - 1);
    lv_obj_set_style_radius(ring, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_color(ring, c, 0);
    lv_obj_set_style_border_width(ring, 2, 0);
    lv_obj_clear_flag(ring, LV_OBJ_FLAG_CLICKABLE);
    // Stock, shank and fluke tips
    lv_point_t* pts[4] = { g_icon_stock, g_icon_shank, g_icon_fluke[0], g_icon_fluke[1] };
    for (int i = 0; i < 4; i++) {
        lv_obj_t* ln = lv_line_create(box);
        lv_line_set_points(ln, pts[i], 2);
        lv_obj_set_style_line_color(ln, c, 0);
        lv_obj_set_style_line_width(ln, 3, 0);
        lv_obj_set_style_line_rounded(ln, true, 0);
        lv_obj_set_pos(ln, 0, 0);
    }
    // Arms
    lv_obj_t* arc = lv_arc_create(box);
    lv_obj_remove_style_all(arc);
    lv_obj_set_size(arc, 2 * R + 3, 2 * R + 3);
    lv_obj_set_pos(arc, cx - R - 1, acy - R - 1);
    lv_arc_set_bg_angles(arc, 20, 160);
    lv_obj_set_style_arc_color(arc, c, LV_PART_MAIN);
    lv_obj_set_style_arc_width(arc, 3, LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(arc, true, LV_PART_MAIN);
    lv_obj_set_style_arc_opa(arc, LV_OPA_TRANSP, LV_PART_INDICATOR);
    lv_obj_clear_flag(arc, LV_OBJ_FLAG_CLICKABLE);
    return box;
}

static void anchor_icon_color(lv_obj_t* box, lv_color_t c) {
    uint32_t cnt = lv_obj_get_child_cnt(box);
    for (uint32_t i = 0; i < cnt; i++) {
        lv_obj_t* ch = lv_obj_get_child(box, i);
        if (lv_obj_check_type(ch, &lv_line_class))     lv_obj_set_style_line_color(ch, c, 0);
        else if (lv_obj_check_type(ch, &lv_arc_class)) lv_obj_set_style_arc_color(ch, c, LV_PART_MAIN);
        else                                           lv_obj_set_style_border_color(ch, c, 0);
    }
}

// Plain circle outline (alarm circles, halo)
static lv_obj_t* make_circle(lv_obj_t* parent, int r, int width, lv_color_t c) {
    lv_obj_t* o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, 2 * r, 2 * r);
    lv_obj_set_style_radius(o, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_color(o, c, 0);
    lv_obj_set_style_border_width(o, width, 0);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    return o;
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

// ── Boat arrow (small canvas, redrawn only when the course changes) ─────────
static void boat_draw(lv_obj_t* cv, float cog_deg) {
    lv_canvas_fill_bg(cv, lv_color_black(), LV_OPA_TRANSP);
    const float c = BOAT_SZ / 2.0f;
    float fa = (cog_deg - 90.0f) * (float)DEG_TO_RAD, perp = fa + (float)M_PI_2;
    // Tip 13 px forward; base 8 px back, 7 px each side
    float x0 = c + 13.0f * cosf(fa), y0 = c + 13.0f * sinf(fa);
    float bx = c - 8.0f * cosf(fa),  by = c - 8.0f * sinf(fa);
    float x1 = bx + 7.0f * cosf(perp), y1 = by + 7.0f * sinf(perp);
    float x2 = bx - 7.0f * cosf(perp), y2 = by - 7.0f * sinf(perp);
    for (int py = 0; py < BOAT_SZ; py++) {
        for (int px = 0; px < BOAT_SZ; px++) {
            float X = px + 0.5f, Y = py + 0.5f;
            float d0 = (x1 - x0) * (Y - y0) - (y1 - y0) * (X - x0);
            float d1 = (x2 - x1) * (Y - y1) - (y2 - y1) * (X - x1);
            float d2 = (x0 - x2) * (Y - y2) - (y0 - y2) * (X - x2);
            bool neg = d0 < 0 || d1 < 0 || d2 < 0, pos = d0 > 0 || d1 > 0 || d2 > 0;
            if (!(neg && pos)) {
                lv_canvas_set_px_color(cv, px, py, BOAT_COL);
                lv_canvas_set_px_opa(cv, px, py, LV_OPA_COVER);
            }
        }
    }
}

// Metres north/east of the view centre to map pixels
static void to_px(float lat, float lon, float ref_lat, float ref_lon, float px_per_m, int* x, int* y) {
    float north = (lat - ref_lat) * 111111.0f;
    float east  = (lon - ref_lon) * 111111.0f * cosf(ref_lat * (float)DEG_TO_RAD);
    float fx = CX + east * px_per_m, fy = MAP_CY - north * px_per_m;
    // Keep within lv_coord_t; anything this far out is off the map anyway
    if (fx < -2000) fx = -2000; if (fx > 2500) fx = 2500;
    if (fy < -2000) fy = -2000; if (fy > 2500) fy = 2500;
    *x = (int)lroundf(fx); *y = (int)lroundf(fy);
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

// ── Drop Here / Anchor Set button ────────────────────────────────────────────
// Blue "Drop Here" until the anchor is set, then green "Anchor Set" until it
// is lifted (tap it again). Moving it is done with the arrows and tick.
#define DROP_FEEDBACK_MS 1500
static void update_drop_btn(int n) {
    if (!a_drop_btn[n] || !a_drop_lbl[n] || a_drop_timer[n]) return;
    bool set = !isnan(g_state[n].anchor_lat) && !isnan(g_state[n].anchor_lon);
    lv_obj_set_style_bg_color(a_drop_btn[n], set ? lv_color_make(30, 140, 60) : lv_color_make(30, 80, 150), 0);
    lv_label_set_text(a_drop_lbl[n], set ? "Anchor Set" : "Drop Here");
    lv_obj_center(a_drop_lbl[n]);
}

static void drop_feedback_end(lv_timer_t* t) {
    int n = (int)(intptr_t)t->user_data;
    a_drop_timer[n] = NULL;
    update_drop_btn(n);
}

// A short message on the button (red "No GPS")
static void drop_message(int n, const char* text, lv_color_t col) {
    if (!a_drop_btn[n] || !a_drop_lbl[n]) return;
    lv_obj_set_style_bg_color(a_drop_btn[n], col, 0);
    lv_label_set_text(a_drop_lbl[n], text);
    lv_obj_center(a_drop_lbl[n]);
    if (a_drop_timer[n]) lv_timer_del(a_drop_timer[n]);
    a_drop_timer[n] = lv_timer_create(drop_feedback_end, DROP_FEEDBACK_MS, (void*)(intptr_t)n);
    lv_timer_set_repeat_count(a_drop_timer[n], 1);
}

// ── Clear track ──────────────────────────────────────────────────────────────
// Wipes the track line and the Max drift. Dropping or lifting the anchor does
// the same; the track is only recorded while the anchor is set.
static void track_clear(int n) {
    g_state[n].track_head    = 0;
    g_state[n].track_count   = 0;
    g_state[n].last_track_ms = 0;
    g_state[n].max_drift_m   = 0.0f;
    Serial.printf("[ANCHOR] s=%d track cleared\n", n);
}

#define CLEAR_LBL_TEXT LV_SYMBOL_TRASH "  Track"
static void clear_feedback_end(lv_timer_t* t) {
    int n = (int)(intptr_t)t->user_data;
    a_clear_timer[n] = NULL;
    if (!a_clear_btn[n] || !a_clear_lbl[n]) return;
    lv_obj_set_style_bg_color(a_clear_btn[n], lv_color_make(40, 50, 75), 0);
    lv_label_set_text(a_clear_lbl[n], CLEAR_LBL_TEXT);
    lv_obj_center(a_clear_lbl[n]);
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

    // ── Map area: circle, track, anchor and boat as objects ─────────────────
    a_map[n] = lv_obj_create(a_bg[n]);
    lv_obj_remove_style_all(a_map[n]);
    lv_obj_set_size(a_map[n], SCR_W, MAP_H);
    lv_obj_set_pos(a_map[n], 0, 0);
    lv_obj_set_style_bg_color(a_map[n], lv_color_make(8, 12, 20), 0);
    lv_obj_set_style_bg_opa(a_map[n], LV_OPA_COVER, 0);
    lv_obj_clear_flag(a_map[n], LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(a_map[n], LV_OBJ_FLAG_GESTURE_BUBBLE);   // swipes pass through

    // Track lines (under everything else)
    if (!a_track_pts[n])
        a_track_pts[n] = (lv_point_t*)heap_caps_malloc(TRACK_SHOW_MAX * sizeof(lv_point_t),
                                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    lv_obj_t** tl[2] = { &a_track_old[n], &a_track_new[n] };
    for (int i = 0; i < 2; i++) {
        *tl[i] = lv_line_create(a_map[n]);
        lv_obj_set_size(*tl[i], SCR_W, MAP_H);
        lv_obj_set_pos(*tl[i], 0, 0);
        lv_obj_set_style_line_width(*tl[i], 2, 0);
        lv_obj_set_style_line_rounded(*tl[i], true, 0);
        lv_obj_set_style_line_color(*tl[i], i ? TRACK_COL_LINE_NEW : TRACK_COL_LINE_OLD, 0);
        lv_obj_add_flag(*tl[i], LV_OBJ_FLAG_HIDDEN);
    }

    // Alarm circle, and the new one while moving the anchor
    a_ring[n] = make_circle(a_map[n], ALARM_RING_R, 2,
                            g_state[n].alarm_armed ? ALARM_COL_ARMED : ALARM_COL_DISARMED);
    lv_obj_set_pos(a_ring[n], CX - ALARM_RING_R, MAP_CY - ALARM_RING_R);
    a_move_ring[n] = make_circle(a_map[n], ALARM_RING_R, 1, ANCHOR_COL_OLD);
    lv_obj_add_flag(a_move_ring[n], LV_OBJ_FLAG_HIDDEN);

    // Anchor, and the flashing new spot (with its halo) while moving
    a_anchor_icon[n] = make_anchor_icon(a_map[n], ANCHOR_COL);
    lv_obj_set_pos(a_anchor_icon[n], CX - ICON_W / 2, MAP_CY - ICON_H / 2);
    a_move_halo[n] = make_circle(a_map[n], 26, 2, ANCHOR_COL);
    lv_obj_add_flag(a_move_halo[n], LV_OBJ_FLAG_HIDDEN);
    a_move_icon[n] = make_anchor_icon(a_map[n], ANCHOR_COL);
    lv_obj_add_flag(a_move_icon[n], LV_OBJ_FLAG_HIDDEN);

    // Boat
    if (!a_boat_buf[n])
        a_boat_buf[n] = (lv_color_t*)heap_caps_malloc(LV_CANVAS_BUF_SIZE_TRUE_COLOR_ALPHA(BOAT_SZ, BOAT_SZ),
                                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (a_boat_buf[n]) {
        a_boat[n] = lv_canvas_create(a_map[n]);
        lv_canvas_set_buffer(a_boat[n], a_boat_buf[n], BOAT_SZ, BOAT_SZ, LV_IMG_CF_TRUE_COLOR_ALPHA);
        lv_obj_add_flag(a_boat[n], LV_OBJ_FLAG_HIDDEN);
    }

    // Nothing shown yet: the first update sets everything
    memset(&a_view[n], 0, sizeof(a_view[n]));
    a_view[n].ref_lat = NAN;
    a_view[n].boat_cog = -1;
    a_view[n].move_x = INT_MIN;
    a_view[n].flash = -1;
    a_view[n].armed = g_state[n].alarm_armed;
    a_view[n].anchor_mode = -1;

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
                        track_clear(s);
                        anchor_save(s);
                        update_drop_btn(s);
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

    // ── Clear track button (bottom-left of map area, the D-pad is bottom-right)
    {
        lv_obj_t* btn = lv_obj_create(a_bg[n]);
        lv_obj_remove_style_all(btn);
        lv_obj_set_size(btn, 104, 44);
        lv_obj_set_pos(btn, 6, MAP_H - 4 - 44);
        lv_obj_set_style_bg_color(btn, lv_color_make(40, 50, 75), 0);
        lv_obj_set_style_bg_opa(btn, LV_OPA_70, 0);
        lv_obj_set_style_bg_color(btn, lv_color_make(80, 100, 150), LV_STATE_PRESSED);
        lv_obj_set_style_radius(btn, 8, 0);
        lv_obj_add_flag(btn, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_t* lbl = lv_label_create(btn);   // default font: has the bin symbol
        lv_label_set_text(lbl, CLEAR_LBL_TEXT);
        lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
        lv_obj_center(lbl);
        a_clear_btn[n] = btn;
        a_clear_lbl[n] = lbl;
        lv_obj_set_user_data(btn, (void*)(intptr_t)n);
        lv_obj_add_event_cb(btn, [](lv_event_t* e) {
            int s = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
            track_clear(s);
            // Green "Cleared" for a moment so the press is seen
            lv_obj_set_style_bg_color(a_clear_btn[s], lv_color_make(30, 140, 60), 0);
            lv_label_set_text(a_clear_lbl[s], LV_SYMBOL_OK "  Cleared");
            lv_obj_center(a_clear_lbl[s]);
            if (a_clear_timer[s]) lv_timer_del(a_clear_timer[s]);
            a_clear_timer[s] = lv_timer_create(clear_feedback_end, DROP_FEEDBACK_MS, (void*)(intptr_t)s);
            lv_timer_set_repeat_count(a_clear_timer[s], 1);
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
    update_drop_btn(n);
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

    // [Drop Here] tap: set the anchor at the boat.
    // [Anchor Set] tap: lift it (anchor cleared, alarm off, track cleared).
    lv_obj_set_user_data(btn_drop, (void*)(intptr_t)n);
    lv_obj_add_event_cb(btn_drop, [](lv_event_t* e) {
        if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
        int s = (int)(intptr_t)lv_obj_get_user_data(lv_event_get_target(e));
        AnchorState& st = g_state[s];
        if (a_drop_timer[s]) { lv_timer_del(a_drop_timer[s]); a_drop_timer[s] = NULL; }
        if (!isnan(st.anchor_lat) && !isnan(st.anchor_lon)) {
            st.anchor_lat = st.anchor_lon = NAN;
            st.move_lat = st.move_lon = NAN;
            st.alarm_armed = false;
            track_clear(s);
            anchor_save(s);
            update_alarm_lbl(s);
            update_home_btn(s);
            update_drop_btn(s);
            Serial.printf("[ANCHOR] s=%d anchor lifted\n", s);
            return;
        }
        float lat = st.last_own_lat, lon = st.last_own_lon;
        if (isnan(lat) || isnan(lon)) { drop_message(s, "No GPS", lv_color_make(180, 30, 30)); return; }
        st.anchor_lat = lat;
        st.anchor_lon = lon;
        track_clear(s);                   // new anchoring, new track
        anchor_save(s);
        update_drop_btn(s);
        Serial.printf("[ANCHOR] s=%d dropped at %.6f,%.6f\n", s, lat, lon);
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
        lv_obj_t* icon = make_anchor_icon(g_alarm_banner, lv_color_white());
        lv_obj_set_pos(icon, 34 - ICON_W / 2, 32 - ICON_H / 2);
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
    if (!a_created[n] || !a_map[n]) return;

    // Use the position with bad fixes left out; none if the GPS is lost
    own_lat = g_gps_ok ? g_pos_lat : NAN;
    own_lon = g_gps_ok ? g_pos_lon : NAN;

    // Store own position for tap-to-anchor conversion
    g_state[n].last_own_lat = own_lat;
    g_state[n].last_own_lon = own_lon;

    // Accumulate track point
    uint32_t now = millis();
    bool has_gps = (!isnan(own_lat) && !isnan(own_lon));
    bool anchored = !isnan(g_state[n].anchor_lat) && !isnan(g_state[n].anchor_lon);
    if (has_gps && anchored && (now - g_state[n].last_track_ms >= TRACK_INTERVAL_MS)) {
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

    // ── Map: change only what has changed ──────────────────────────────────────
    AnchorView& v = a_view[n];
    AnchorState& st = g_state[n];
    float px_per_m = (float)ALARM_RING_R / st.radius_m;   // ALARM_RING_R px = radius

    // View centre: the anchor if set, else the boat
    float ref_lat = has_anchor ? st.anchor_lat : (has_gps ? own_lat : NAN);
    float ref_lon = has_anchor ? st.anchor_lon : (has_gps ? own_lon : NAN);
    bool have_view = !isnan(ref_lat);

    // Alarm circle colour
    if (v.armed != (int)st.alarm_armed) {
        v.armed = st.alarm_armed;
        lv_obj_set_style_border_color(a_ring[n], st.alarm_armed ? ALARM_COL_ARMED : ALARM_COL_DISARMED, 0);
    }

    // Track: rebuilt when a point is added or the view moves or zooms
    bool view_changed = !have_view || isnan(v.ref_lat) || ref_lat != v.ref_lat ||
                        ref_lon != v.ref_lon || st.radius_m != v.radius;
    if (a_track_pts[n] && st.track_lat &&
        (view_changed || st.track_head != v.track_head || st.track_count != v.track_count)) {
        v.ref_lat = have_view ? ref_lat : NAN; v.ref_lon = ref_lon; v.radius = st.radius_m;
        v.track_head = st.track_head; v.track_count = st.track_count;
        uint16_t cnt = st.track_count;
        int np = 0, split = 0;
        if (have_view && cnt >= 2) {
            int stride = (cnt + TRACK_SHOW_MAX - 2) / (TRACK_SHOW_MAX - 1);
            if (stride < 1) stride = 1;
            int new_from = cnt - (int)(TRACK_NEW_MS / TRACK_INTERVAL_MS);   // first "recent" sample
            if (new_from < 0) new_from = 0;
            for (int i = 0; i < cnt && np < TRACK_SHOW_MAX; i += stride) {
                if (i + stride >= cnt) i = cnt - 1;          // always end on the newest
                uint16_t idx = (st.track_head + TRACK_MAX - cnt + i) % TRACK_MAX;
                int x, y;
                to_px(st.track_lat[idx], st.track_lon[idx], ref_lat, ref_lon, px_per_m, &x, &y);
                a_track_pts[n][np] = { (lv_coord_t)x, (lv_coord_t)y };
                if (i <= new_from) split = np;
                np++;
            }
        }
        if (np >= 2 && split > 0) {
            lv_line_set_points(a_track_old[n], a_track_pts[n], split + 1);
            lv_obj_clear_flag(a_track_old[n], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(a_track_old[n], LV_OBJ_FLAG_HIDDEN);
        }
        if (np - split >= 2) {
            lv_line_set_points(a_track_new[n], a_track_pts[n] + split, np - split);
            lv_obj_clear_flag(a_track_new[n], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(a_track_new[n], LV_OBJ_FLAG_HIDDEN);
        }
    }

    // Anchor: not set yet (dim, on the boat), set, or dimmed while moving
    bool moving = has_anchor && anchor_moving(n);
    int mode = !has_anchor ? 0 : (moving ? 2 : 1);
    if (mode != v.anchor_mode) {
        v.anchor_mode = mode;
        // Not set: the view is centred on the boat, so the anchor sits on it
        anchor_icon_color(a_anchor_icon[n], mode == 1 ? ANCHOR_COL : ANCHOR_COL_OLD);
    }

    // New spot while moving: its circle, and the anchor flashing with a halo
    int mx = INT_MIN, my = INT_MIN;
    if (moving) to_px(st.move_lat, st.move_lon, ref_lat, ref_lon, px_per_m, &mx, &my);
    if (mx != v.move_x || my != v.move_y) {
        v.move_x = mx; v.move_y = my;
        if (mx == INT_MIN) {
            lv_obj_add_flag(a_move_ring[n], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_set_pos(a_move_ring[n], mx - ALARM_RING_R, my - ALARM_RING_R);
            lv_obj_set_pos(a_move_halo[n], mx - 26, my - 26);
            lv_obj_set_pos(a_move_icon[n], mx - ICON_W / 2, my - ICON_H / 2);
            lv_obj_clear_flag(a_move_ring[n], LV_OBJ_FLAG_HIDDEN);
        }
    }
    int flash = moving ? (int)((now / ANCHOR_FLASH_MS) % 2) : -1;
    if (flash != v.flash) {
        v.flash = flash;
        if (flash == 0) {
            lv_obj_clear_flag(a_move_icon[n], LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(a_move_halo[n], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(a_move_icon[n], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(a_move_halo[n], LV_OBJ_FLAG_HIDDEN);
        }
    }

    // Boat: moved when its position changes, redrawn when the course turns
    if (a_boat[n]) {
        if (has_gps && have_view) {
            int bx, by;
            to_px(own_lat, own_lon, ref_lat, ref_lon, px_per_m, &bx, &by);
            float d = sqrtf((float)((bx - CX) * (bx - CX) + (by - MAP_CY) * (by - MAP_CY)));
            if (d > BOAT_CLIP_R) {   // keep it on the screen, at the edge
                bx = CX + (int)((bx - CX) * BOAT_CLIP_R / d);
                by = MAP_CY + (int)((by - MAP_CY) * BOAT_CLIP_R / d);
            }
            int cog5 = isnan(cog_deg) ? 0 : ((int)lroundf(cog_deg / 5.0f) * 5) % 360;
            if (cog5 < 0) cog5 += 360;
            if (cog5 != v.boat_cog) { v.boat_cog = cog5; boat_draw(a_boat[n], (float)cog5); lv_obj_invalidate(a_boat[n]); }
            if (bx != v.boat_x || by != v.boat_y || lv_obj_has_flag(a_boat[n], LV_OBJ_FLAG_HIDDEN)) {
                v.boat_x = bx; v.boat_y = by;
                lv_obj_set_pos(a_boat[n], bx - BOAT_SZ / 2, by - BOAT_SZ / 2);
                lv_obj_clear_flag(a_boat[n], LV_OBJ_FLAG_HIDDEN);
            }
        } else if (!lv_obj_has_flag(a_boat[n], LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_add_flag(a_boat[n], LV_OBJ_FLAG_HIDDEN);
        }
    }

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
    if (strcmp(buf, a_view[n].status) != 0) {
        strncpy(a_view[n].status, buf, sizeof(a_view[n].status) - 1);
        lv_label_set_text(a_status_lbl[n], buf);
    }

    // ── Depth label ───────────────────────────────────────────────────────────
    if (a_depth_lbl[n]) {
        if (!isnan(depth_m)) {
            char dbuf[32];
            snprintf(dbuf, sizeof(dbuf), "D: %.1fm", depth_m);
            if (strcmp(dbuf, a_view[n].depth) != 0) {
                strncpy(a_view[n].depth, dbuf, sizeof(a_view[n].depth) - 1);
                lv_label_set_text(a_depth_lbl[n], dbuf);
            }
            a_depth_lbl_used[n] = true;
        } else if (!a_depth_lbl_used[n] && a_view[n].depth[0]) {
            a_view[n].depth[0] = 0;
            lv_label_set_text(a_depth_lbl[n], "");
        }
    }
}

// ── Destroy ───────────────────────────────────────────────────────────────────
void anchor_display_destroy(int n) {
    if (!a_created[n]) return;
    if (a_bg[n]) { lv_obj_del(a_bg[n]); a_bg[n] = NULL; }
    // (a_track_pts and a_boat_buf are kept for the next create)
    a_map[n] = a_ring[n] = a_move_ring[n] = a_move_halo[n] = NULL;
    a_anchor_icon[n] = a_move_icon[n] = a_boat[n] = NULL;
    a_track_old[n] = a_track_new[n] = NULL;
    a_status_lbl[n] = NULL;
    a_alarm_lbl[n]  = NULL;
    a_radius_lbl[n] = NULL;
    a_home_btn[n]   = NULL;
    a_home_lbl[n]   = NULL;
    if (a_drop_timer[n]) { lv_timer_del(a_drop_timer[n]); a_drop_timer[n] = NULL; }
    a_drop_btn[n]   = NULL;
    a_drop_lbl[n]   = NULL;
    if (a_clear_timer[n]) { lv_timer_del(a_clear_timer[n]); a_clear_timer[n] = NULL; }
    a_clear_btn[n]  = NULL;
    a_clear_lbl[n]  = NULL;
    a_depth_lbl[n]  = NULL;
    a_depth_lbl_used[n] = false;
    // Track PSRAM buffers are intentionally kept across destroy/create
    // so the track survives a display type change.
    a_created[n] = false;
}
