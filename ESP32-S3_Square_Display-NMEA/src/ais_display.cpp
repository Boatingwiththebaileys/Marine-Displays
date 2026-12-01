#include "psram_alloc.h"
#include "ais_display.h"
#include "ui.h"
#include "screen_config_c_api.h"
#include "unit_convert.h"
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
#define DISPLAY_CX       240
#define DISPLAY_CY       240
#define PLOT_RADIUS      210
#define OWN_SHIP_SIZE     14
#define TARGET_SIZE        8
#define NM_TO_METRES   1852.0f
#define DEG_TO_RAD     (M_PI / 180.0f)
#define RAD_TO_DEG     (180.0f / M_PI)

static const float range_nm[]  = { 0.1f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f };
#define AIS_RANGE_MAX_IDX     6
#define AIS_RANGE_DEFAULT_IDX 4   // 5 NM
static const int   ring_count[] = {  5,    5,    5,    4,    5,    5,     4    };
//  ring intervals:               0.02  0.1  0.2   0.5   1.0   2.0    5.0  NM

// ─── AIS target data ─────────────────────────────────────────────────────────
typedef struct {
    float lat, lon;     // degrees
    float cog;          // degrees true
    float sog;          // knots
    char  name[21];
    char  mmsi[12];
    bool  valid;
    bool  has_pos;      // a position has arrived (NMEA 2000 can send the name first)
    uint32_t seen_ms;   // millis() when last heard
    char  id[64];       // Signal K context without "vessels.", or the NMEA 2000 MMSI
} AisTarget;

static AisTarget* g_ais_targets = psram_array<AisTarget>(AIS_MAX_TARGETS);  // PSRAM, see psram_alloc.h
static int        g_ais_target_count = 0;
static SemaphoreHandle_t g_ais_mutex = xSemaphoreCreateMutex();   // targets are written from another task
static unsigned long g_ais_last_fetch = 0;
static int           g_ais_fail_count = 0;
static bool          g_ais_self_key_failed = false;
#define AIS_FETCH_INTERVAL_MS 5000
#define AIS_FAIL_BACKOFF_MAX  60000   // back off to 1 min after repeated failures
#define AIS_TARGET_EXPIRE_MS  600000UL  // drop a target not heard from for 10 minutes
#define AIS_MAX_NAMES 10           // names shown on at most this many targets (nearest)
static volatile uint32_t g_ais_gen = 0;  // bumped when target data changes

// ─── LVGL objects per screen ─────────────────────────────────────────────────
// The plot is built from LVGL objects, not a canvas, so a change only redraws
// the small area around what moved. Repainting a whole 480x480 canvas about
// once a second made the picture slip sideways now and then: the canvas and
// the frame buffer are both in PSRAM, and the panel's DMA ran short.
#define AIS_MAX_RINGS 5
static lv_obj_t*   a_bg[NUM_SCREENS]        = {};
static lv_obj_t*   a_range_lbl[NUM_SCREENS] = {};
static lv_obj_t*   a_sog_lbl[NUM_SCREENS]   = {};
static lv_obj_t*   a_cog_lbl[NUM_SCREENS]   = {};
static lv_obj_t*   a_tgt_lbl[NUM_SCREENS]   = {};
static lv_obj_t*   a_north[NUM_SCREENS]     = {};
static lv_obj_t*   a_ring[NUM_SCREENS][AIS_MAX_RINGS] = {};
static int         a_ring_range[NUM_SCREENS] = {-1,-1,-1,-1,-1};
static lv_obj_t*   a_zoom_btn[NUM_SCREENS][2] = {};   // [0] = -, [1] = +
// Range changed on the display: saved when the AIS screen is left (saving to
// internal flash briefly glitches the picture, so not while it's being watched),
// or this long after the last press if the screen is never left
#define AIS_RANGE_SAVE_LATEST_MS 300000UL
static int           g_range_save_screen = -1;
static unsigned long g_range_save_at = 0;
static unsigned long g_range_retry_at = 0;   // after a save that has to be retried
static lv_obj_t*  (*a_tgt_line)[AIS_MAX_TARGETS] = psram_array<lv_obj_t*[AIS_MAX_TARGETS]>(NUM_SCREENS);
static lv_obj_t*  (*a_tgt_name)[AIS_MAX_TARGETS] = psram_array<lv_obj_t*[AIS_MAX_TARGETS]>(NUM_SCREENS);
// Triangle points for each target's line object (LVGL keeps the pointer)
static lv_point_t (*a_tgt_pts)[AIS_MAX_TARGETS][4] = psram_array<lv_point_t[AIS_MAX_TARGETS][4]>(NUM_SCREENS);

// ─── Redraw state (module scope so create() can force a redraw) ──────────────
static unsigned long a_last_redraw[NUM_SCREENS] = {};
static uint32_t      a_prev_gen[NUM_SCREENS]    = {};
static float         a_prev_cog[NUM_SCREENS]    = {NAN,NAN,NAN,NAN,NAN};
static float         a_prev_sog[NUM_SCREENS]    = {NAN,NAN,NAN,NAN,NAN};
static float         a_prev_hdg[NUM_SCREENS]    = {NAN,NAN,NAN,NAN,NAN};
static float         a_prev_lat[NUM_SCREENS]    = {NAN,NAN,NAN,NAN,NAN};
static float         a_prev_lon[NUM_SCREENS]    = {NAN,NAN,NAN,NAN,NAN};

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

// ─── Target list ─────────────────────────────────────────────────────────────
// Up to AIS_MAX_TARGETS targets. When the list is full, a new target takes the
// slot of one not heard from for AIS_TARGET_EXPIRE_MS, or else of the farthest
// one if the new target is nearer, so the plot keeps the nearest vessels.
// Names go in a separate cache: they arrive rarely (on NMEA 2000, separately
// from positions), so a target that only gets a slot later still has its name.
extern volatile float g_nav_latitude;
extern volatile float g_nav_longitude;

typedef struct { char id[64]; char name[21]; char mmsi[12]; } AisName;
#define AIS_NAME_CACHE 256
static AisName* g_ais_names = psram_array<AisName>(AIS_NAME_CACHE);   // ~25 KB PSRAM
static int      g_ais_name_next = 0;

static AisName* name_cache_find(const char* id) {
    for (int i = 0; i < AIS_NAME_CACHE; i++)
        if (g_ais_names[i].id[0] && strcmp(g_ais_names[i].id, id) == 0) return &g_ais_names[i];
    return NULL;
}

static void name_cache_put(const char* id, const char* name, const char* mmsi) {
    AisName* e = name_cache_find(id);
    if (!e) {
        e = &g_ais_names[g_ais_name_next];
        g_ais_name_next = (g_ais_name_next + 1) % AIS_NAME_CACHE;
        memset(e, 0, sizeof(*e));
        strncpy(e->id, id, sizeof(e->id) - 1);
    }
    if (name && name[0]) strncpy(e->name, name, sizeof(e->name) - 1);
    if (mmsi && mmsi[0]) strncpy(e->mmsi, mmsi, sizeof(e->mmsi) - 1);
}

// Index of the target with this id, or -1. Call with g_ais_mutex held.
static int ais_find(const char* id) {
    for (int i = 0; i < g_ais_target_count; i++)
        if (g_ais_targets[i].valid && strcmp(g_ais_targets[i].id, id) == 0) return i;
    return -1;
}

// Slot for a new target at lat/lon (see above), or -1 to leave it out.
static int ais_alloc_slot(float lat, float lon) {
    if (g_ais_target_count < AIS_MAX_TARGETS) return g_ais_target_count++;
    uint32_t now = millis();
    for (int i = 0; i < g_ais_target_count; i++)
        if (now - g_ais_targets[i].seen_ms > AIS_TARGET_EXPIRE_MS) return i;
    if (isnan(lat) || isnan(lon)) return -1;
    float olat = g_nav_latitude, olon = g_nav_longitude;
    if (isnan(olat) || isnan(olon)) {           // own position unknown: replace the oldest
        int old = 0;
        for (int i = 1; i < g_ais_target_count; i++)
            if ((int32_t)(g_ais_targets[i].seen_ms - g_ais_targets[old].seen_ms) < 0) old = i;
        return old;
    }
    int far = -1;
    float far_d = -1.0f;
    for (int i = 0; i < g_ais_target_count; i++) {
        const AisTarget& t = g_ais_targets[i];
        float d = t.has_pos ? haversine_m(olat, olon, t.lat, t.lon) : INFINITY;
        if (d > far_d) { far_d = d; far = i; }
    }
    if (far >= 0 && haversine_m(olat, olon, lat, lon) < far_d) return far;
    return -1;
}

// Add a new target (with any name already heard). Call with g_ais_mutex held.
static int ais_add(const char* id, float lat, float lon) {
    int idx = ais_alloc_slot(lat, lon);
    if (idx < 0) return -1;
    AisTarget& t = g_ais_targets[idx];
    memset(&t, 0, sizeof(t));
    strncpy(t.id, id, sizeof(t.id) - 1);
    t.valid = true;
    t.seen_ms = millis();
    const AisName* nm = name_cache_find(id);
    if (nm) {
        strncpy(t.name, nm->name, sizeof(t.name) - 1);
        strncpy(t.mmsi, nm->mmsi, sizeof(t.mmsi) - 1);
    }
    g_ais_gen++;
    return idx;
}

// Static shapes (LVGL keeps pointers to these; same for every screen)
static lv_point_t xhair_v_pts[2] = {{0, 0}, {0, 2 * PLOT_RADIUS}};
static lv_point_t xhair_h_pts[2] = {{0, 0}, {2 * PLOT_RADIUS, 0}};
// Own ship: a diamond 16 wide and 2*OWN_SHIP_SIZE tall, pointing up
static lv_point_t own_pts[5] = {{8, 0}, {16, OWN_SHIP_SIZE}, {8, 2 * OWN_SHIP_SIZE}, {0, OWN_SHIP_SIZE}, {8, 0}};

static lv_obj_t* make_line(lv_obj_t* parent, lv_color_t col, int width) {
    lv_obj_t* l = lv_line_create(parent);
    lv_obj_set_style_line_color(l, col, 0);
    lv_obj_set_style_line_width(l, width, 0);
    lv_obj_clear_flag(l, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    return l;
}

// Show/hide without invalidating when nothing changes
static void set_shown(lv_obj_t* o, bool shown) {
    if (!o) return;
    bool hidden = lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN);
    if (hidden != shown) return;
    if (shown) lv_obj_clear_flag(o, LV_OBJ_FLAG_HIDDEN);
    else       lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

static void set_text_if_changed(lv_obj_t* lbl, const char* txt) {
    if (lbl && strcmp(lv_label_get_text(lbl), txt) != 0) lv_label_set_text(lbl, txt);
}

// Range rings (rebuilt only when the range changes)
static void build_rings(int n, int range_idx) {
    for (int r = 0; r < AIS_MAX_RINGS; r++) {
        if (a_ring[n][r]) { lv_obj_del(a_ring[n][r]); a_ring[n][r] = NULL; }
    }
    int n_rings = ring_count[range_idx];
    if (n_rings > AIS_MAX_RINGS) n_rings = AIS_MAX_RINGS;
    lv_color_t ring_col = lv_color_make(40, 80, 40);
    for (int r = 1; r <= n_rings; r++) {
        int ring_r = (PLOT_RADIUS * r) / n_rings;
        lv_obj_t* c = lv_obj_create(a_bg[n]);
        lv_obj_remove_style_all(c);
        lv_obj_set_size(c, ring_r * 2 + 1, ring_r * 2 + 1);
        lv_obj_align(c, LV_ALIGN_CENTER, 0, 0);
        lv_obj_set_style_radius(c, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_border_color(c, ring_col, 0);
        lv_obj_set_style_border_width(c, 1, 0);
        lv_obj_set_style_border_opa(c, LV_OPA_COVER, 0);
        lv_obj_clear_flag(c, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_move_background(c);   // under the targets
        a_ring[n][r - 1] = c;
    }
    a_ring_range[n] = range_idx;
}

// ─── Range buttons ───────────────────────────────────────────────────────────
extern bool save_screen_config_now(int s);
extern void tap_reset_ignore_press();

// + zooms in (smaller range), - zooms out (bigger range)
static void zoom_btn_cb(lv_event_t* e) {
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSED) { tap_reset_ignore_press(); return; }   // not a brightness tap
    if (code != LV_EVENT_CLICKED) return;
    int v = (int)(intptr_t)lv_event_get_user_data(e);
    int n = v / 2, dir = (v % 2) ? -1 : 1;
    if (n < 0 || n >= NUM_SCREENS) return;
    int idx = screen_configs[n].graph_time_range;
    if (idx > AIS_RANGE_MAX_IDX) idx = AIS_RANGE_DEFAULT_IDX;
    int nidx = idx + dir;
    if (nidx < 0 || nidx > AIS_RANGE_MAX_IDX) return;
    screen_configs[n].graph_time_range = (uint8_t)nidx;
    a_last_redraw[n] = 0;   // update the plot on the next pass
    g_range_save_screen = n;
    g_range_save_at = millis() + AIS_RANGE_SAVE_LATEST_MS;
    g_range_retry_at = 0;
    Serial.printf("[AIS] range -> %g NM (screen %d)\n", range_nm[nidx], n + 1);
}

static lv_obj_t* make_zoom_btn(int n, int plus) {
    lv_obj_t* b = lv_btn_create(a_bg[n]);
    lv_obj_set_size(b, 56, 56);
    lv_obj_align(b, LV_ALIGN_BOTTOM_RIGHT, -8, plus ? -72 : -8);
    lv_obj_set_style_radius(b, 10, 0);
    lv_obj_set_style_bg_color(b, lv_color_make(0, 40, 20), 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_70, 0);
    lv_obj_set_style_bg_color(b, lv_color_make(40, 100, 40), LV_STATE_PRESSED);
    lv_obj_set_style_border_color(b, lv_color_make(100, 200, 100), 0);
    lv_obj_set_style_border_width(b, 2, 0);
    lv_obj_set_style_shadow_width(b, 0, 0);
    lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t* l = lv_label_create(b);
    lv_label_set_text(l, plus ? "+" : "-");
    lv_obj_set_style_text_font(l, &inter_24, 0);
    lv_obj_set_style_text_color(l, lv_color_make(100, 200, 100), 0);
    lv_obj_center(l);
    lv_obj_add_event_cb(b, zoom_btn_cb, LV_EVENT_ALL, (void*)(intptr_t)(n * 2 + plus));
    return b;
}

// Called from loop(): saves a range changed on the display once its screen is
// left (or after AIS_RANGE_SAVE_LATEST_MS)
void ais_display_poll() {
    if (g_range_save_screen < 0) return;
    bool left = ui_get_current_screen() != g_range_save_screen + 1;   // 1-based
    if (!left && (long)(millis() - g_range_save_at) < 0) return;
    if (g_range_retry_at && (long)(millis() - g_range_retry_at) < 0) return;
    int s = g_range_save_screen;
    if (save_screen_config_now(s)) { g_range_save_screen = -1; g_range_retry_at = 0; }
    else g_range_retry_at = millis() + 5000;   // try again shortly
}

// ─── Public: Create ──────────────────────────────────────────────────────────
void ais_display_create(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;
    ais_display_destroy(n);

    if (!g_ais_mutex) g_ais_mutex = xSemaphoreCreateMutex();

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

    // Background panel
    lv_color_t bg_col = parse_color(screen_configs[n].number_bg_color[0]
                                     ? screen_configs[n].number_bg_color : "#001020");
    a_bg[n] = lv_obj_create(scr);
    lv_obj_set_size(a_bg[n], 480, 480);
    lv_obj_set_pos(a_bg[n], 0, 0);
    lv_obj_set_style_bg_color(a_bg[n], bg_col, 0);
    lv_obj_set_style_bg_opa(a_bg[n], LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(a_bg[n], 0, 0);
    lv_obj_set_style_radius(a_bg[n], 0, 0);
    lv_obj_set_style_pad_all(a_bg[n], 0, 0);
    lv_obj_clear_flag(a_bg[n], LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(a_bg[n], LV_OBJ_FLAG_FLOATING);  // Ignore parent layout

    // Cross hairs through the centre
    lv_color_t xhair_col = lv_color_make(30, 60, 30);
    lv_obj_t* xv = make_line(a_bg[n], xhair_col, 1);
    lv_line_set_points(xv, xhair_v_pts, 2);
    lv_obj_set_pos(xv, DISPLAY_CX, DISPLAY_CY - PLOT_RADIUS);
    lv_obj_t* xh = make_line(a_bg[n], xhair_col, 1);
    lv_line_set_points(xh, xhair_h_pts, 2);
    lv_obj_set_pos(xh, DISPLAY_CX - PLOT_RADIUS, DISPLAY_CY);

    // Own ship (centre, pointing up)
    lv_obj_t* own = make_line(a_bg[n], lv_color_white(), 2);
    lv_line_set_points(own, own_pts, 5);
    lv_obj_set_pos(own, DISPLAY_CX - 8, DISPLAY_CY - OWN_SHIP_SIZE);

    // North marker (moved round the plot as the boat turns)
    a_north[n] = lv_label_create(a_bg[n]);
    lv_label_set_text(a_north[n], "N");
    lv_obj_set_style_text_font(a_north[n], &inter_16, 0);
    lv_obj_set_style_text_color(a_north[n], lv_color_make(255, 50, 50), 0);
    lv_obj_set_align(a_north[n], LV_ALIGN_CENTER);
    lv_obj_set_pos(a_north[n], 0, -(PLOT_RADIUS + 12));

    // Target triangles and names, hidden until used
    lv_color_t tgt_col  = lv_color_make(0, 180, 255);
    lv_color_t name_col = lv_color_make(0, 150, 220);
    for (int t = 0; t < AIS_MAX_TARGETS; t++) {
        a_tgt_line[n][t] = make_line(a_bg[n], tgt_col, 2);
        lv_obj_add_flag(a_tgt_line[n][t], LV_OBJ_FLAG_HIDDEN);
        memset(a_tgt_pts[n][t], 0, sizeof(a_tgt_pts[n][t]));
        lv_obj_t* nm = lv_label_create(a_bg[n]);
        lv_label_set_text(nm, "");
        lv_obj_set_style_text_font(nm, &inter_16, 0);
        lv_obj_set_style_text_color(nm, name_col, 0);
        lv_obj_set_align(nm, LV_ALIGN_TOP_MID);
        lv_obj_add_flag(nm, LV_OBJ_FLAG_HIDDEN);
        a_tgt_name[n][t] = nm;
    }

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

    // Range buttons, bottom right
    a_zoom_btn[n][0] = make_zoom_btn(n, 0);
    a_zoom_btn[n][1] = make_zoom_btn(n, 1);

    // Force a full update on the next update call (after a destroy+create,
    // e.g. when the screen's settings are saved).
    a_ring_range[n] = -1;
    a_last_redraw[n] = 0;
    a_prev_cog[n] = a_prev_sog[n] = a_prev_hdg[n] = NAN;
    a_prev_lat[n] = a_prev_lon[n] = NAN;

    Serial.printf("[AIS] Display created on screen %d\n", n);
}

// ─── Public: Update ──────────────────────────────────────────────────────────
void ais_display_update(int n, float own_lat, float own_lon,
                        float own_cog, float own_sog, float own_hdg) {
    if (n < 0 || n >= NUM_SCREENS) return;
    if (!a_bg[n]) return;

    // Range from config (repurpose graph_time_range field)
    uint8_t range_idx = screen_configs[n].graph_time_range;
    if (range_idx > AIS_RANGE_MAX_IDX) range_idx = AIS_RANGE_DEFAULT_IDX;
    float range = range_nm[range_idx];
    float range_m = range * NM_TO_METRES;

    // Only update when something on the plot changed: target data, own
    // course/speed, or own position by more than about a pixel. At most once
    // a second, plus every 30 s so expired targets drop off.
    unsigned long now = millis();
    uint32_t gen = g_ais_gen;
    bool own_moved = (isnan(own_lat) != isnan(a_prev_lat[n]))
                  || (!isnan(own_lat) && !isnan(own_lon) && !isnan(a_prev_lon[n]) &&
                      haversine_m(own_lat, own_lon, a_prev_lat[n], a_prev_lon[n]) > range_m / PLOT_RADIUS);
    bool data_changed = (gen != a_prev_gen[n]) || own_moved
                     || (isnan(own_cog) != isnan(a_prev_cog[n]))
                     || (!isnan(own_cog) && fabsf(own_cog - a_prev_cog[n]) > 0.5f)
                     || (isnan(own_hdg) != isnan(a_prev_hdg[n]))
                     || (!isnan(own_hdg) && fabsf(own_hdg - a_prev_hdg[n]) > 0.5f)
                     || (isnan(own_sog) != isnan(a_prev_sog[n]))
                     || (!isnan(own_sog) && fabsf(own_sog - a_prev_sog[n]) > 0.05f);
    unsigned long since = now - a_last_redraw[n];
    bool due = (a_last_redraw[n] == 0) || since >= 30000;
    if (!due && !(data_changed && since >= 1000)) return;
    a_last_redraw[n] = now;
    a_prev_gen[n]  = gen;
    a_prev_cog[n]  = own_cog;
    a_prev_sog[n]  = own_sog;
    a_prev_hdg[n]  = own_hdg;
    a_prev_lat[n]  = own_lat;
    a_prev_lon[n]  = own_lon;

    if (range_idx != a_ring_range[n]) build_rings(n, range_idx);

    // Head-up: rotate by heading, falling back to COG
    float ref_hdg = isnan(own_hdg) ? own_cog : own_hdg;
    float rot = isnan(ref_hdg) ? 0.0f : ref_hdg;

    // ── North marker ─────────────────────────────────────────────────────────
    {
        float na = -rot * DEG_TO_RAD;
        int nx = (int)((PLOT_RADIUS + 12) * sinf(na));
        int ny = -(int)((PLOT_RADIUS + 12) * cosf(na));
        lv_obj_set_pos(a_north[n], nx, ny);   // only redraws if it moved
    }

    // ── AIS targets ──────────────────────────────────────────────────────────
    if (g_ais_mutex && xSemaphoreTake(g_ais_mutex, pdMS_TO_TICKS(20))) {
        int visible_count = 0;
        bool have_own = !isnan(own_lat) && !isnan(own_lon);
        float tgt_dist[AIS_MAX_TARGETS];   // < 0 when not on the plot
        for (int t = 0; t < AIS_MAX_TARGETS; t++) {
            bool show = false;
            tgt_dist[t] = -1.0f;
            const AisTarget& tg = g_ais_targets[t];
            if (have_own && t < g_ais_target_count && tg.valid && tg.has_pos &&
                now - tg.seen_ms <= AIS_TARGET_EXPIRE_MS) {
                float dist_m = haversine_m(own_lat, own_lon, tg.lat, tg.lon);
                if (dist_m <= range_m) {
                    show = true;
                    float brg = bearing_deg(own_lat, own_lon, tg.lat, tg.lon);
                    float rel_rad = (brg - rot) * DEG_TO_RAD;
                    float r_px = (dist_m / range_m) * PLOT_RADIUS;
                    int tx = DISPLAY_CX + (int)(r_px * sinf(rel_rad));
                    int ty = DISPLAY_CY - (int)(r_px * cosf(rel_rad));

                    // Triangle pointing along the target's COG (head-up)
                    float ta = (tg.cog - rot) * DEG_TO_RAD;
                    int bx  = tx + (int)(TARGET_SIZE * sinf(ta));
                    int by  = ty - (int)(TARGET_SIZE * cosf(ta));
                    int plx = tx + (int)(TARGET_SIZE * 0.5f * sinf(ta + 2.4f));
                    int ply = ty - (int)(TARGET_SIZE * 0.5f * cosf(ta + 2.4f));
                    int srx = tx + (int)(TARGET_SIZE * 0.5f * sinf(ta - 2.4f));
                    int sry = ty - (int)(TARGET_SIZE * 0.5f * cosf(ta - 2.4f));
                    int mx = min(bx, min(plx, srx)), my = min(by, min(ply, sry));
                    lv_point_t pts[4] = {
                        {(lv_coord_t)(bx - mx),  (lv_coord_t)(by - my)},
                        {(lv_coord_t)(plx - mx), (lv_coord_t)(ply - my)},
                        {(lv_coord_t)(srx - mx), (lv_coord_t)(sry - my)},
                        {(lv_coord_t)(bx - mx),  (lv_coord_t)(by - my)}};
                    lv_obj_t* ln = a_tgt_line[n][t];
                    if (memcmp(pts, a_tgt_pts[n][t], sizeof(pts)) != 0) {
                        lv_obj_invalidate(ln);   // clear the old shape
                        memcpy(a_tgt_pts[n][t], pts, sizeof(pts));
                        lv_line_set_points(ln, a_tgt_pts[n][t], 4);
                    }
                    lv_obj_set_pos(ln, mx, my);

                    // Name under the triangle (shown below for the nearest ones)
                    set_text_if_changed(a_tgt_name[n][t], tg.name[0] ? tg.name : tg.mmsi);
                    lv_obj_set_pos(a_tgt_name[n][t], tx - DISPLAY_CX, ty + TARGET_SIZE + 2);
                    tgt_dist[t] = dist_m;
                    visible_count++;
                }
            }
            set_shown(a_tgt_line[n][t], show);
        }

        // Name every target on the plot, or only the nearest AIS_MAX_NAMES
        // when there are more, so a busy plot doesn't fill with text
        for (int t = 0; t < AIS_MAX_TARGETS; t++) {
            bool show_name = false;
            if (tgt_dist[t] >= 0.0f) {
                int nearer = 0;
                for (int u = 0; u < AIS_MAX_TARGETS && nearer < AIS_MAX_NAMES; u++) {
                    if (u != t && tgt_dist[u] >= 0.0f &&
                        (tgt_dist[u] < tgt_dist[t] || (tgt_dist[u] == tgt_dist[t] && u < t)))
                        nearer++;
                }
                show_name = nearer < AIS_MAX_NAMES;
            }
            set_shown(a_tgt_name[n][t], show_name);
        }
        xSemaphoreGive(g_ais_mutex);

        char buf[16];
        snprintf(buf, sizeof(buf), "TGT: %d", visible_count);
        set_text_if_changed(a_tgt_lbl[n], buf);
    }

    // ── Info labels ──────────────────────────────────────────────────────────
    char buf[32];
    snprintf(buf, sizeof(buf), range >= 1.0f ? "%.0f NM" : "%.1f NM", range);
    set_text_if_changed(a_range_lbl[n], buf);
    if (isnan(own_sog)) snprintf(buf, sizeof(buf), "SOG ---");
    else                snprintf(buf, sizeof(buf), "SOG %.1f kn", own_sog);
    set_text_if_changed(a_sog_lbl[n], buf);
    if (isnan(own_cog)) snprintf(buf, sizeof(buf), "COG ---");
    else                snprintf(buf, sizeof(buf), "COG %03.0f\xc2\xb0", own_cog);
    set_text_if_changed(a_cog_lbl[n], buf);
}

// ─── Public: Destroy ─────────────────────────────────────────────────────────
void ais_display_destroy(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;

    if (a_bg[n]) { lv_obj_del(a_bg[n]); a_bg[n] = NULL; }   // deletes all children
    a_range_lbl[n] = NULL;
    a_sog_lbl[n] = NULL;
    a_cog_lbl[n] = NULL;
    a_tgt_lbl[n] = NULL;
    a_north[n] = NULL;
    a_zoom_btn[n][0] = a_zoom_btn[n][1] = NULL;
    for (int r = 0; r < AIS_MAX_RINGS; r++) a_ring[n][r] = NULL;
    a_ring_range[n] = -1;
    for (int t = 0; t < AIS_MAX_TARGETS; t++) { a_tgt_line[n][t] = NULL; a_tgt_name[n][t] = NULL; }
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

    if (!g_ais_mutex) g_ais_mutex = xSemaphoreCreateMutex();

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
    http.useHTTP10(true);   // no chunked encoding, so the reply can be parsed off the connection
    http.begin(url);
    int httpCode = http.GET();
    if (httpCode != 200) {
        http.end();
        g_ais_fail_count++;
        if (g_ais_fail_count == 1) Serial.printf("[AIS] vessels fetch failed (%d), backing off\n", httpCode);
        return;
    }

    // Parse straight off the connection, keeping only what the plot needs.
    // The full list is often 100 KB or more, nearly all of it our own vessel's
    // data, and nested deeper than ArduinoJson's default limit of 10 levels
    // (e.g. notifications.electrical.ac.shore.phase.A.current.values...).
    JsonDocument filter;
    filter["*"]["navigation"]["position"]["value"] = true;
    filter["*"]["navigation"]["position"]["latitude"] = true;
    filter["*"]["navigation"]["position"]["longitude"] = true;
    filter["*"]["navigation"]["courseOverGroundTrue"]["value"] = true;
    filter["*"]["navigation"]["speedOverGround"]["value"] = true;
    filter["*"]["name"] = true;
    filter["*"]["mmsi"] = true;

    BasicJsonDocument<PsramAllocatorAis> doc(16384);
    DeserializationError err = deserializeJson(doc, http.getStream(),
                                               DeserializationOption::Filter(filter),
                                               DeserializationOption::NestingLimit(40));
    http.end();
    if (err) {
        g_ais_fail_count++;   // back off rather than retry a bad reply every 5 s
        if (g_ais_fail_count == 1) Serial.printf("[AIS] vessels parse error: %s\n", err.c_str());
        return;
    }

    // Success — reset failure tracking
    g_ais_fail_count = 0;
    g_ais_self_key_failed = false;

    if (!xSemaphoreTake(g_ais_mutex, pdMS_TO_TICKS(100))) return;

    g_ais_target_count = 0;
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

        // Nearest first when there are more vessels than slots
        int slot = ais_alloc_slot(lat, lon);
        if (slot < 0) continue;
        AisTarget& tgt = g_ais_targets[slot];
        memset(&tgt, 0, sizeof(tgt));   // zeroed padding keeps the change check below stable
        strncpy(tgt.id, key, sizeof(tgt.id) - 1);
        tgt.lat = lat;
        tgt.lon = lon;
        tgt.valid = true;
        tgt.has_pos = true;
        tgt.seen_ms = (uint32_t)now;    // fresh, so ais_alloc_slot doesn't count it as expired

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
        tgt.name[0] = '\0';
        if (vessel.containsKey("name")) {
            const char* nm = vessel["name"].is<const char*>() ? vessel["name"].as<const char*>() : NULL;
            if (!nm && vessel["name"].containsKey("value"))
                nm = vessel["name"]["value"].as<const char*>();
            if (nm) { strncpy(tgt.name, nm, 20); tgt.name[20] = '\0'; }
        }

        // MMSI
        tgt.mmsi[0] = '\0';
        if (vessel.containsKey("mmsi")) {
            const char* m = vessel["mmsi"].as<const char*>();
            if (m) { strncpy(tgt.mmsi, m, 11); tgt.mmsi[11] = '\0'; }
        } else if (strlen(key) <= 11) {
            strncpy(tgt.mmsi, key, 11);
            tgt.mmsi[11] = '\0';
        }

    }

    // Only bump the generation (and so update the plot) if the list changed:
    // position, course, speed and name of each target.
    static uint32_t last_hash = 0;
    uint32_t h = 2166136261u ^ (uint32_t)g_ais_target_count;
    for (int i = 0; i < g_ais_target_count; i++) {
        const uint8_t* b = (const uint8_t*)&g_ais_targets[i];
        for (size_t k = 0; k < offsetof(AisTarget, mmsi); k++) { h ^= b[k]; h *= 16777619u; }
    }
    if (h != last_hash) { last_hash = h; g_ais_gen++; }
    static int last_count = -1;
    if (g_ais_target_count != last_count) {
        last_count = g_ais_target_count;
        Serial.printf("[AIS] %d targets (read in %lu ms)\n", last_count, millis() - now);
    }

    xSemaphoreGive(g_ais_mutex);
}

// ─── N2K AIS target update (called from NMEA 2000 PGN handlers) ─────────────
void ais_n2k_update_position(uint32_t mmsi, double lat, double lon,
                             double cog_deg, double sog_kn) {
    // Filter own vessel by MMSI
    extern String saved_own_mmsi;
    if (saved_own_mmsi.length() > 0 && (uint32_t)saved_own_mmsi.toInt() == mmsi) return;

    if (!g_ais_mutex || !xSemaphoreTake(g_ais_mutex, pdMS_TO_TICKS(50))) return;
    char id[12];
    snprintf(id, sizeof(id), "%lu", (unsigned long)mmsi);
    int idx = ais_find(id);
    if (idx < 0) {
        idx = ais_add(id, (float)lat, (float)lon);
        if (idx >= 0 && !g_ais_targets[idx].mmsi[0]) strncpy(g_ais_targets[idx].mmsi, id, sizeof(g_ais_targets[idx].mmsi) - 1);
    }
    if (idx >= 0) {
        AisTarget& t = g_ais_targets[idx];
        if (!t.has_pos || t.lat != (float)lat || t.lon != (float)lon ||
            t.cog != (float)cog_deg || t.sog != (float)sog_kn) g_ais_gen++;
        t.lat = (float)lat;
        t.lon = (float)lon;
        t.cog = (float)cog_deg;
        t.sog = (float)sog_kn;
        t.has_pos = true;
        t.seen_ms = millis();
    }
    xSemaphoreGive(g_ais_mutex);
}

void ais_n2k_update_name(uint32_t mmsi, const char* name) {
    if (!name || !name[0]) return;
    // Filter own vessel by MMSI
    extern String saved_own_mmsi;
    if (saved_own_mmsi.length() > 0 && (uint32_t)saved_own_mmsi.toInt() == mmsi) return;

    if (!g_ais_mutex || !xSemaphoreTake(g_ais_mutex, pdMS_TO_TICKS(50))) return;
    char id[12];
    snprintf(id, sizeof(id), "%lu", (unsigned long)mmsi);
    name_cache_put(id, name, id);   // kept even if the target has no slot yet
    int idx = ais_find(id);
    if (idx >= 0 && strncmp(g_ais_targets[idx].name, name, sizeof(g_ais_targets[idx].name) - 1) != 0) {
        strncpy(g_ais_targets[idx].name, name, sizeof(g_ais_targets[idx].name) - 1);
        g_ais_gen++;
    }
    xSemaphoreGive(g_ais_mutex);
}
