// nav_display.cpp — Navigation screen (see nav_display.h).
//
// The attitude indicator, the two side tapes and the heading tape are each one
// LVGL object drawn by a DRAW_MAIN callback, so a change redraws one object
// rather than moving dozens of lines and labels. The small readouts are
// ordinary labels.
//
// The panel's pixels are wider than tall (UI_PX_ASPECT_X in ui.h): x distances
// in the attitude indicator are scaled by it, so roll angles and the roll
// scale are true on the glass.

#include "psram_alloc.h"
#include "nav_display.h"
#include "screen_config_c_api.h"
#include "unit_convert.h"
#include "ui.h"
#include "value_label.h"
#include "signalk_config.h"     // get_fresh_value_by_path
#include "attitude_display.h"   // attitude_set_level
#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>   // strcasecmp

// ── Layout (800 x 480) ───────────────────────────────────────────────────
// Side columns: small readout, tape, small readout. The tapes' readout boxes
// line up with the centre of the attitude indicator. Heading across the bottom.
// These are the positions with every part shown. A part set to None isn't
// built: a tape grows into a missing readout's space, and without the heading
// tape everything above it grows down to the bottom (see nav_display_create).
#define GAP     8
#define COL_W   142
#define L_X     GAP                                  // 8
#define R_X     (UI_SCR_W - GAP - COL_W)             // 650
#define ADI_X   (L_X + COL_W + 12)                   // 162
#define ADI_W   (R_X - 12 - ADI_X)                   // 476
#define ADI_Y   GAP
#define ADI_H   384                                  // centre y = 200
#define BOX_H   80                                   // small readouts
#define TAPE_Y  (ADI_Y + BOX_H + GAP)                // 96
#define TAPE_H  (ADI_H - 2 * (BOX_H + GAP))          // 208
#define HDG_X   GAP
#define HDG_Y   (ADI_Y + ADI_H + GAP)                // 400
#define HDG_W   (UI_SCR_W - 2 * GAP)
#define HDG_H   (UI_SCR_H - GAP - HDG_Y)             // 72

// ── Attitude indicator ───────────────────────────────────────────────────
#define ADI_RADIUS   28
#define PPD          8.0f    // pixels per degree of pitch
#define LADDER_WIN   110     // ladder lines drawn within this distance of the centre
#define ROLL_R       150     // roll scale radius
#define AX           UI_PX_ASPECT_X
// Perspective grid on the ground (nav_grid): square tiles, the eye one tile
// above them
#define GRID_TILE_M      10.0f   // moving: a tile is this many metres across at Tile Size 100 %
                                 // (the eye stays this high, whatever the tile size)
#define GRID_REDRAW_MS   100     // moving: redrawn at most this often for the grid alone

// ── Tapes ────────────────────────────────────────────────────────────────
#define TAPE_BOX_H   56      // readout box
#define HDG_PPD      5.0f    // heading tape, pixels per degree
// Trend vectors (as on aircraft displays): a magenta bar along each tape's
// scale, from the readout to where the value will be in 6 s at its present
// rate of change
#define TREND_S      6.0f    // seconds ahead
#define TREND_TAU_S  1.5f    // smoothing of the rate (s)
#define TREND_MIN    1.0f    // heading: shorter than this (degrees): not shown
#define TREND_MIN_PX 8       // side tapes: shorter than this (px): not shown (it would be
                             // under the readout's point, and sensor noise would redraw the tape)
static const lv_color_t TREND_COL = LV_COLOR_MAKE(0xFF, 0x00, 0xFF);

// Set Level button: bottom middle of the attitude indicator (on the ground)
#define SET_BTN_D      36
#define SET_BTN_INSET  14

// Data fields overlaid in the attitude indicator's corners, in three sizes
// (nav_corner_size): Large, Medium about 2/3 of it, Small about 1/2
#define CORNER_INSET   10
typedef struct { int w, h; const lv_font_t* font; } CornerSize;
static const CornerSize CORNER_SIZES[3] = {
    {112, 78, &inter_32},     // Large
    { 80, 58, &inter_24},     // Medium
    { 56, 40, &inter_12},     // Small
};

#define LABEL_H        20      // label row: inter_16

#define DEG2RAD(d)   ((d) * 0.017453293f)

static const lv_color_t SKY_COL   = LV_COLOR_MAKE(0x1E, 0x7C, 0xF0);
static const lv_color_t GND_COL   = LV_COLOR_MAKE(0x7A, 0x46, 0x10);
static const lv_color_t GRID_COL  = LV_COLOR_MAKE(0x94, 0x5E, 0x26);   // faint, on the ground
static const lv_color_t TAPE_COL  = LV_COLOR_MAKE(0x50, 0x50, 0x50);
static const lv_color_t DIM_COL   = LV_COLOR_MAKE(0xB0, 0xB0, 0xB0);
static const lv_color_t AMBER_COL = LV_COLOR_MAKE(0xFF, 0xB0, 0x00);

// A tape's rate of change, for its trend vector (zeroed = none yet)
typedef struct {
    float      rate;       // units/s, smoothed; NAN = not known
    float      last;       // the reading it was last worked out from
    uint32_t   last_ms;    // when; 0 = none
    lv_coord_t px;         // the bar as drawn: px from the readout (+ = right / up), 0 = none
} Trend;

typedef struct {
    lv_obj_t* obj;
    float value;           // last good value (the tape stays there when data stops)
    bool  has_value;       // a value has been seen
    bool  fresh;           // current value is good
    float span;            // range of values shown over the tape's height
    char  text[24];        // readout box
    char  unit[16];
    char  desc[40];
    lv_color_t color;
    lv_coord_t cy_off;     // side tapes: readout box centre, from the tape's top
    Trend trend;
} Tape;

typedef struct {
    lv_obj_t* box;
    lv_obj_t* desc;        // label row: name on the left ("..." if too long)...
    lv_obj_t* unit;        // ...unit on the right
    lv_obj_t* val;
    lv_coord_t x, y, w, h; // the box
    const lv_font_t* font; // value font (a smaller one is used if the text doesn't fit,
                           // unless fixed)
    bool fixed;            // always `font`: the corner overlays, so they don't jump about
    char text[32];
    char unit_text[16];
    char desc_text[40];
} Field;

// Field slots: the four readouts beside the tapes, then the four corners
#define NAV_SMALL_FIELDS 8
static int field_slot(int nav_field) {
    if (nav_field >= NAV_LEFT_TOP && nav_field <= NAV_RIGHT_BOTTOM) return nav_field - NAV_LEFT_TOP;
    if (nav_field >= NAV_ADI_TL && nav_field <= NAV_ADI_BR) return 4 + nav_field - NAV_ADI_TL;
    return -1;
}

typedef struct {
    lv_obj_t* root;
    lv_obj_t* adi;
    lv_obj_t* set_btn;
    lv_obj_t* confirm;           // "Set level?" popup (hidden until the button is tapped)
    lv_obj_t* confirm_vals;      // its "Pitch .. Roll .." line
    lv_timer_t* confirm_timer;   // closes the popup if left open; NULL while hidden
    float pitch, roll;
    bool  att_valid;
    Tape  tape[2];
    Tape  hdg;             // value in degrees; span unused
    // Ground grid that moves (NAV_GRID_MOVE): where the boat is within its
    // tile (tiles east and north, 0..1) and which way it's heading
    float    grid_e, grid_n, grid_hdg;
    uint32_t grid_ms;      // last nav_display_set_motion; 0 = none
    float    grid_drawn_e, grid_drawn_n, grid_drawn_hdg;   // as last drawn
    uint32_t grid_drawn_ms;
    Field field[NAV_SMALL_FIELDS];   // see field_slot
    bool  created;
    uint32_t build_id;     // see nav_display_build_id
} NavScreen;

static NavScreen* nav = psram_array<NavScreen>(NUM_SCREENS);

// ── Tape graphs: history ─────────────────────────────────────────────────
// Kept apart from NavScreen so it survives the screen being rebuilt; cleared
// when the tape's field or time range changes.
#define GRAPH_PTS 100
static const uint16_t GRAPH_RANGE_S[6] = {10, 30, 60, 300, 600, 1800};   // as the Graph screen
typedef struct {
    float    v[GRAPH_PTS];   // ring; v[head] is the newest
    uint16_t head, count;
    uint32_t last_ms;
    uint32_t sig;            // field + time range it was collected for
} GraphHist;
static GraphHist (*g_hist)[2] = psram_array<GraphHist[2]>(NUM_SCREENS);

static uint32_t graph_sig(int s, int side) {
    ScreenConfig* c = &screen_configs[s];
    uint32_t h = 2166136261u;                 // FNV-1a of the path, then the range
    for (const char* p = nav_field_path(c, side == 0 ? NAV_LEFT_TAPE : NAV_RIGHT_TAPE); p && *p; p++)
        h = (h ^ (uint8_t)*p) * 16777619u;
    return (h ^ c->nav_graph_range[side]) * 16777619u;
}

// ── Small helpers ────────────────────────────────────────────────────────
static lv_color_t parse_hex_color(const char* hex, lv_color_t fallback) {
    unsigned int r, g, b;
    if (hex && hex[0] == '#' && sscanf(hex, "#%02x%02x%02x", &r, &g, &b) == 3)
        return lv_color_make((uint8_t)r, (uint8_t)g, (uint8_t)b);
    return fallback;
}

static void copy_str(char* dst, size_t n, const char* src) {
    strncpy(dst, src ? src : "", n - 1);
    dst[n - 1] = '\0';
}

static lv_obj_t* bg_img_obj(int s) {
    switch (s) {
        case 0: return ui_RevTemp;
        case 1: return ui_RevFuel;
        case 2: return ui_TempExhaust;
        case 3: return ui_FuelTemp;
        case 4: return ui_OilTemp;
        default: return NULL;
    }
}

static void fill(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y1, lv_coord_t x2, lv_coord_t y2,
                 lv_color_t c, lv_opa_t opa = LV_OPA_COVER) {
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = c;
    d.bg_opa = opa;
    lv_area_t a = {x1, y1, x2, y2};
    lv_draw_rect(dc, &d, &a);
}

static void poly(lv_draw_ctx_t* dc, const lv_point_t* p, uint16_t n, lv_color_t c) {
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = c;
    d.bg_opa = LV_OPA_COVER;
    lv_draw_polygon(dc, &d, p, n);
}

static void line(lv_draw_ctx_t* dc, lv_point_t a, lv_point_t b, lv_color_t c, lv_coord_t w) {
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = c;
    d.width = w;
    lv_draw_line(dc, &d, &a, &b);
}

// Text in the box x1..x2 from y (one line, cut off at the box)
static void text(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y, lv_coord_t x2, const char* txt,
                 const lv_font_t* f, lv_color_t c, lv_text_align_t align) {
    if (!txt || !txt[0]) return;
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.font = f;
    d.color = c;
    d.align = align;
    d.flag = LV_TEXT_FLAG_EXPAND;     // don't wrap
    lv_area_t a = {x1, y, x2, (lv_coord_t)(y + f->line_height)};
    lv_draw_label(dc, &d, &a, txt, NULL);
}

// Text width in a font
static lv_coord_t text_w(const char* txt, const lv_font_t* f) { return value_text_width(txt, f); }

// Copy txt into out, shortened with "..." to fit max_w in font f
static void fit_ellipsis(char* out, size_t n, const char* txt, const lv_font_t* f, lv_coord_t max_w) {
    strncpy(out, txt ? txt : "", n - 1);
    out[n - 1] = '\0';
    if (max_w <= 0) { out[0] = '\0'; return; }
    if (text_w(out, f) <= max_w) return;
    size_t len = strlen(out);
    while (len > 0) {
        len--;
        while (len > 0 && ((unsigned char)out[len] & 0xC0) == 0x80) len--;   // whole UTF-8 characters
        if (len + 4 > n) continue;
        memcpy(out + len, "...", 4);
        if (text_w(out, f) <= max_w) return;
    }
    out[0] = '\0';
}

// A label row from x1 to x2: name on the left ("..." if too long), unit on
// the right
static void label_row(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y, lv_coord_t x2,
                      const char* name, const char* unit, lv_color_t c) {
    lv_coord_t uw = (unit && unit[0]) ? LV_MIN(text_w(unit, &inter_16), (x2 - x1) / 2) : 0;
    if (uw) text(dc, x2 - uw, y, x2, unit, &inter_16, c, LV_TEXT_ALIGN_RIGHT);
    char buf[48];
    fit_ellipsis(buf, sizeof(buf), name, &inter_16, x2 - x1 - uw - (uw ? 6 : 0));
    text(dc, x1, y, x2 - uw - (uw ? 6 : 0), buf, &inter_16, c, LV_TEXT_ALIGN_LEFT);
}

// Smallest of 1, 2, 5 x 10^n that is >= x
static float nice_ceil(float x) {
    if (!(x > 0.0f)) return 1.0f;
    float p = powf(10.0f, floorf(log10f(x)));
    float m = x / p;
    float r = m <= 1.0001f ? 1.0f : m <= 2.0001f ? 2.0f : m <= 5.0001f ? 5.0f : 10.0f;
    return r * p;
}

// A tape's rate of change from its readings, for the trend vector (so the
// bar ends where the tape is heading for). Readings often arrive less often
// than this is called, so it's smoothed over ~TREND_TAU_S. wrap: degrees,
// the shortest way round. A step bigger than `jump` (a change of source, a
// value wrapping round) restarts it rather than showing a spike. Returns the
// rate per second; NAN = no data.
static float trend_update(Trend& tr, float v, bool fresh, bool wrap, float jump) {
    const uint32_t now = millis();
    if (!fresh) {
        tr.rate = NAN;
        tr.last_ms = 0;
    } else if (!tr.last_ms || now - tr.last_ms > 3000) {   // first, or after a gap
        tr.rate = 0.0f;
        tr.last = v;
        tr.last_ms = now;
    } else if (now - tr.last_ms >= 50) {
        float dt = (now - tr.last_ms) / 1000.0f;
        float d = v - tr.last;
        if (wrap) {
            if (d > 180.0f) d -= 360.0f;
            if (d < -180.0f) d += 360.0f;
        }
        if (!(fabsf(d) <= jump) || isnan(tr.rate)) tr.rate = 0.0f;
        else tr.rate += (1.0f - expf(-dt / TREND_TAU_S)) * (d / dt - tr.rate);
        tr.last = v;
        tr.last_ms = now;
    }
    return tr.rate;
}

// Readout box: white outline, black inside. On a side tape it has a point
// towards the tape's scale (tip_x; 0 = no point).
static void readout_box(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y1, lv_coord_t x2, lv_coord_t y2,
                        lv_coord_t tip_x) {
    const lv_color_t W = lv_color_white(), K = lv_color_black();
    lv_coord_t cy = (y1 + y2) / 2;
    fill(dc, x1, y1, x2, y2, W);
    if (tip_x) {
        lv_coord_t base = tip_x > x2 ? x2 - 1 : x1 + 1;
        lv_point_t t[3] = {{base, (lv_coord_t)(cy - 12)}, {tip_x, cy}, {base, (lv_coord_t)(cy + 12)}};
        poly(dc, t, 3, W);
    }
    fill(dc, x1 + 2, y1 + 2, x2 - 2, y2 - 2, K);
    if (tip_x) {
        int dir = tip_x > x2 ? 1 : -1;
        lv_coord_t base = tip_x > x2 ? x2 - 3 : x1 + 3;
        lv_point_t t[3] = {{base, (lv_coord_t)(cy - 9)}, {(lv_coord_t)(tip_x - 3 * dir), cy},
                           {base, (lv_coord_t)(cy + 9)}};
        poly(dc, t, 3, K);
    }
}

// The readout's text, as big as fits between x1 and x2, centred on cy
static void readout_text(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t x2, lv_coord_t cy,
                         const char* txt, lv_color_t c) {
    // Where digits sit in each font's line: centre them on cy
    const lv_font_t* f = &inter_48;
    lv_coord_t y = cy - 30;
    if (text_w(txt, f) > x2 - x1) { f = &inter_24; y = cy - 14; }
    char buf[24];
    value_fit_text(buf, sizeof(buf), txt, f, x2 - x1);
    text(dc, x1, y, x2, buf, f, c, LV_TEXT_ALIGN_CENTER);
}

// ── Attitude indicator ───────────────────────────────────────────────────
// Liang-Barsky: clip the segment p..q to |x| <= L, |y| <= L. False if none of it is inside.
static bool clip_square(float& px, float& py, float& qx, float& qy, float L) {
    float t0 = 0.0f, t1 = 1.0f;
    const float dx = qx - px, dy = qy - py;
    const float pp[4] = {-dx, dx, -dy, dy};
    const float qq[4] = {px + L, L - px, py + L, L - py};
    for (int i = 0; i < 4; i++) {
        if (pp[i] == 0.0f) { if (qq[i] < 0.0f) return false; continue; }
        float r = qq[i] / pp[i];
        if (pp[i] < 0.0f) { if (r > t1) return false; if (r > t0) t0 = r; }
        else              { if (r < t0) return false; if (r < t1) t1 = r; }
    }
    const float ax = px + t0 * dx, ay = py + t0 * dy;
    qx = px + t1 * dx; qy = py + t1 * dy;
    px = ax; py = ay;
    return true;
}

// Perspective grid on the ground: a floor of square tiles seen from H tiles
// above it, through a pinhole (so its straight lines stay straight). The grid
// is fixed to the world: the boat is at (e, n) tiles east and north within its
// tile, heading hdg degrees. A point f tiles ahead and r to starboard is
// F*H/f below the vanishing line and F*r/f along it, F matching the pitch
// ladder's scale near the horizon. With `spread` (px) the vanishing line is
// that far above the horizon and the floor is cut off at the horizon: the
// lines then reach it spread out instead of meeting at a point, and the
// cross lines stay far enough apart to draw all the way up to it.
// at() places a point in the rolled frame; w and h are the box in square px.
template <typename At>
static void draw_ground_grid(lv_draw_ctx_t* dc, At at, float hd, float w, float h,
                             float e, float n, float hdg, float spread, float H) {
    const float F = 57.29578f * PPD;
    const float L = sqrtf(w * w + h * h) / 2.0f + 4.0f;     // the box, however it's rolled
    const float vy = hd - spread;                           // the vanishing line
    const float FMIN = F * H / (2.0f * L + spread);         // nearer than this: below the box
    const float FMAX = spread > 0.5f ? F * H / spread : INFINITY;   // at the horizon
    // How far out lines are drawn (tiles from the boat). Cross lines: until
    // they'd be under 3 px apart, or reach the horizon. Lines running away:
    // as far out as can be seen at that distance.
    const float f_far = fminf(FMAX, sqrtf(F * H / 3.0f));
    const float n_cross = f_far, n_lat = L * f_far / F;
    const int N = (int)fminf(30.0f, ceilf(fmaxf(n_cross, n_lat)) + 1.0f);
    const float sn = sinf(DEG2RAD(hdg)), cs = cosf(DEG2RAD(hdg));
    for (int fam = 0; fam < 2; fam++) {                     // lines running north, then east
        for (int i = -N; i <= N; i++) {
            // A point on the line and its direction, east / north from the boat
            float pe = fam == 0 ? i - e : -e, pn = fam == 0 ? -n : i - n;
            float de = fam == 0 ? 0.0f : 1.0f, dn = fam == 0 ? 1.0f : 0.0f;
            // ...as ahead (f) / to starboard (r)
            float f0 = pe * sn + pn * cs, r0 = pe * cs - pn * sn;
            float fd = de * sn + dn * cs, rd = de * cs - dn * sn;
            if (fd < 0.0f) { fd = -fd; rd = -rd; }          // pointing ahead
            // Out of range? (between the two limits as the line turns from
            // across the view to along it)
            float dist = fabsf(r0 * fd - f0 * rd);
            if (dist > n_cross + (n_lat - n_cross) * fd * fd + 0.5f) continue;
            float x1, y1, x2, y2;
            if (fd < 1e-4f) {                               // across the view: level
                if (f0 <= FMIN || f0 >= FMAX) continue;
                x1 = -L; x2 = L;
                y1 = y2 = vy + F * H / f0;
            } else {
                // From where it meets the horizon (or the vanishing point) to
                // the nearest point drawn
                if (isinf(FMAX)) { x1 = F * rd / fd; y1 = hd; }
                else {
                    float t = (FMAX - f0) / fd;
                    x1 = F * (r0 + t * rd) / FMAX; y1 = hd;
                }
                float t = (FMIN - f0) / fd;
                x2 = F * (r0 + t * rd) / FMIN; y2 = vy + F * H / FMIN;
            }
            if (!clip_square(x1, y1, x2, y2, L)) continue;
            // In short pieces: LVGL's cost for a slanted line goes with the
            // box around it
            float len = sqrtf((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
            int pieces = (int)(len / 40.0f) + 1;
            lv_point_t prev = at(x1, y1);
            for (int k = 1; k <= pieces; k++) {
                float u = (float)k / pieces;
                lv_point_t p = at(x1 + u * (x2 - x1), y1 + u * (y2 - y1));
                line(dc, prev, p, GRID_COL, 1);
                prev = p;
            }
        }
    }
}

static void adi_draw_cb(lv_event_t* e) {
    const int scr = (int)(intptr_t)lv_event_get_user_data(e);
    NavScreen& n = nav[scr];
    lv_obj_t* obj = lv_event_get_target(e);
    lv_draw_ctx_t* dc = lv_event_get_draw_ctx(e);
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    const lv_color_t W = lv_color_white(), K = lv_color_black();
    const float cx = (a.x1 + a.x2 + 1) * 0.5f, cy = (a.y1 + a.y2 + 1) * 0.5f;

    float pitch = n.att_valid ? n.pitch : 0.0f, roll = n.att_valid ? n.roll : 0.0f;
    if (pitch > 90.0f) pitch = 90.0f;                      // straight up / down at most
    if (pitch < -90.0f) pitch = -90.0f;
    const float sn = sinf(DEG2RAD(roll)), cs = cosf(DEG2RAD(roll));
    const float hd = pitch * PPD;    // horizon's distance below the centre (bow up = horizon down)

    // A point in the rolled frame: `along` the horizon (right +) and `down`
    // from the centre (towards the ground +), in square pixels.
    auto at = [&](float along, float down) -> lv_point_t {
        float dx = cs * along + sn * down;
        float dy = -sn * along + cs * down;
        return {(lv_coord_t)lroundf(cx + dx * AX), (lv_coord_t)lroundf(cy + dy)};
    };

    // Ground: the part of the box below the horizon. Clip the box to that
    // half-plane (it stays convex, as lv_draw_polygon needs). The sky is the
    // object's own background.
    {
        float px[4] = {(float)a.x1, (float)a.x2 + 1, (float)a.x2 + 1, (float)a.x1};
        float py[4] = {(float)a.y1, (float)a.y1, (float)a.y2 + 1, (float)a.y2 + 1};
        auto below = [&](float x, float y) { return sn * (x - cx) / AX + cs * (y - cy) - hd; };
        lv_point_t out[8];
        int cnt = 0;
        for (int i = 0; i < 4; i++) {
            int j = (i + 1) % 4;
            float di = below(px[i], py[i]), dj = below(px[j], py[j]);
            if (di >= 0) out[cnt++] = {(lv_coord_t)lroundf(px[i]), (lv_coord_t)lroundf(py[i])};
            if ((di >= 0) != (dj >= 0)) {
                float t = di / (di - dj);
                out[cnt++] = {(lv_coord_t)lroundf(px[i] + t * (px[j] - px[i])),
                              (lv_coord_t)lroundf(py[i] + t * (py[j] - py[i]))};
            }
        }
        if (cnt >= 3) poly(dc, out, (uint16_t)cnt, GND_COL);
    }

    // Perspective grid on the ground (nav_grid)
    if (screen_configs[scr].nav_grid & NAV_GRID_ON) {
        const bool moving = screen_configs[scr].nav_grid & NAV_GRID_MOVE;
        // Spread: 100 % puts the vanishing line half the box's height above
        // the horizon. Tile size: the eye is 1 standard tile up.
        const float bh = (float)(a.y2 - a.y1 + 1);
        draw_ground_grid(dc, at, hd, (float)(a.x2 - a.x1 + 1) / AX, bh,
                         moving ? n.grid_e : 0.0f, moving ? n.grid_n : 0.0f, moving ? n.grid_hdg : 0.0f,
                         nav_grid_spread_pct(&screen_configs[scr]) * bh / 200.0f,
                         100.0f / nav_grid_tile_pct(&screen_configs[scr]));
        n.grid_drawn_e = n.grid_e;
        n.grid_drawn_n = n.grid_n;
        n.grid_drawn_hdg = n.grid_hdg;
        n.grid_drawn_ms = millis();
    }

    // Horizon
    line(dc, at(-1000, hd), at(1000, hd), W, 2);

    // Pitch ladder to ±90°: long lines every 10° (numbered), shorter at 5°
    // and 2.5°; at ±90° (straight up / down) a small diamond instead
    for (int i = -36; i <= 36; i++) {
        if (i == 0) continue;
        float deg = i * 2.5f;
        if (abs(i) == 36) {
            float down = hd - deg * PPD;
            if (fabsf(down) > LADDER_WIN + 20) continue;
            lv_point_t d[4] = {at(0, down - 12), at(12, down), at(0, down + 12), at(-12, down)};
            poly(dc, d, 4, W);
            lv_point_t din[4] = {at(0, down - 7), at(7, down), at(0, down + 7), at(-7, down)};
            poly(dc, din, 4, i > 0 ? SKY_COL : GND_COL);   // hollow, in the colour behind it
            continue;
        }
        float down = hd - deg * PPD;
        if (fabsf(down) > LADDER_WIN) continue;
        float hw = (i % 4 == 0) ? 60.0f : (i % 2 == 0) ? 30.0f : 14.0f;
        line(dc, at(-hw, down), at(hw, down), W, 2);
        if (i % 4 == 0) {
            char buf[8];
            snprintf(buf, sizeof(buf), "%d", abs((int)deg));
            for (int side = -1; side <= 1; side += 2) {
                lv_point_t p = at(side * (hw + 24), down);
                text(dc, p.x - 22, p.y - 14, p.x + 22, buf, &inter_24, W, LV_TEXT_ALIGN_CENTER);
            }
        }
    }

    // Roll scale, fixed to the case: ticks at 10, 20, 30, 45 and 60° each side
    {
        static const int ang[] = {10, 20, 30, 45, 60};
        for (int k = 0; k < 5; k++) {
            for (int side = -1; side <= 1; side += 2) {
                float r = DEG2RAD(side * ang[k]);
                float len = (ang[k] == 30 || ang[k] == 60) ? 20.0f : 12.0f;
                lv_point_t p1 = {(lv_coord_t)lroundf(cx + sinf(r) * ROLL_R * AX), (lv_coord_t)lroundf(cy - cosf(r) * ROLL_R)};
                lv_point_t p2 = {(lv_coord_t)lroundf(cx + sinf(r) * (ROLL_R + len) * AX),
                                 (lv_coord_t)lroundf(cy - cosf(r) * (ROLL_R + len))};
                line(dc, p1, p2, W, 3);
            }
        }
        // Zero mark: a fixed triangle pointing down at the top of the scale
        lv_point_t z[3] = {{(lv_coord_t)lroundf(cx - 11 * AX), (lv_coord_t)lroundf(cy - ROLL_R - 18)},
                           {(lv_coord_t)lroundf(cx + 11 * AX), (lv_coord_t)lroundf(cy - ROLL_R - 18)},
                           {(lv_coord_t)lroundf(cx), (lv_coord_t)lroundf(cy - ROLL_R - 2)}};
        poly(dc, z, 3, W);
        // Roll pointer: turns with the horizon, pointing up at the scale
        lv_point_t p[3] = {at(-11, -ROLL_R + 18), at(11, -ROLL_R + 18), at(0, -ROLL_R + 2)};
        poly(dc, p, 3, W);
    }

    // Fixed boat symbol: two L-shaped bars and a centre square, black with a
    // white outline
    {
        const lv_coord_t x = (lv_coord_t)cx, y = (lv_coord_t)cy;
        for (int side = -1; side <= 1; side += 2) {
            lv_coord_t outer = x + side * 150, inner = x + side * 62;
            lv_coord_t bx1 = LV_MIN(outer, inner), bx2 = LV_MAX(outer, inner);
            lv_coord_t tx1 = side < 0 ? inner - 12 : inner, tx2 = tx1 + 12;
            fill(dc, bx1, y - 6, bx2, y + 6, W);            // bar
            fill(dc, tx1, y - 6, tx2, y + 24, W);           // tab down at the inner end
            fill(dc, bx1 + 2, y - 4, bx2 - 2, y + 4, K);
            fill(dc, tx1 + 2, y - 4, tx2 - 2, y + 22, K);
        }
        fill(dc, x - 8, y - 8, x + 8, y + 8, W);
        fill(dc, x - 5, y - 5, x + 5, y + 5, K);
    }

    if (!n.att_valid) {
        const char* msg = "NO ATTITUDE DATA";
        lv_coord_t w = text_w(msg, &inter_24) + 20;
        lv_coord_t y = (lv_coord_t)cy + 60;
        fill(dc, (lv_coord_t)cx - w / 2, y - 4, (lv_coord_t)cx + w / 2, y + 30, K, LV_OPA_70);
        text(dc, (lv_coord_t)cx - w / 2, y, (lv_coord_t)cx + w / 2, msg, &inter_24, AMBER_COL, LV_TEXT_ALIGN_CENTER);
    }
}

// ── Side tapes ───────────────────────────────────────────────────────────

// The tape's history is kept for its graph and for its stat (either may be
// shown without the other)
static bool tape_history_wanted(const ScreenConfig* c, int side) {
    return c->nav_graph_on[side] || nav_graph_stat(c->nav_graph_opts[side]) != NAV_STAT_NONE;
}

// Decimals for the graph's labels and the stat: as the tape's value box
// (format_value_text): the tape's Decimals setting, else whole percentages
// or the field's usual decimals
static int tape_decimals(int s, int side) {
    const Tape& t = nav[s].tape[side];
    int dp = screen_value_decimals(&screen_configs[s], side == 0 ? NAV_LEFT_TAPE : NAV_RIGHT_TAPE);
    if (dp < 0) dp = strcmp(t.unit, "%") == 0 ? 0 : get_display_decimals(t.desc);
    return dp;
}

// The tape's chosen stat over its history (the graph time range), one line
// from ty between gx1 and gx2, drawn like the graph's axis labels: name
// left, value right
static void draw_tape_stat(lv_draw_ctx_t* dc, int s, int side, lv_coord_t gx1, lv_coord_t gx2,
                           lv_coord_t ty) {
    const int stat = nav_graph_stat(screen_configs[s].nav_graph_opts[side]);
    if (!stat || gx2 - gx1 < 24) return;
    const GraphHist& h = g_hist[s][side];
    float vals[GRAPH_PTS];
    int n = 0;
    double sum = 0;
    for (int i = 0; i < h.count; i++) {
        float v = h.v[(h.head + GRAPH_PTS - i) % GRAPH_PTS];
        if (isfinite(v)) { vals[n++] = v; sum += v; }
    }
    char b[16] = "--";
    if (n > 0) {
        // Sorted copy (at most 100 values) for the median, min and max
        for (int i = 1; i < n; i++) {
            float x = vals[i];
            int j = i - 1;
            while (j >= 0 && vals[j] > x) { vals[j + 1] = vals[j]; j--; }
            vals[j + 1] = x;
        }
        const double mean = sum / n;
        float r;
        switch (stat) {
            case NAV_STAT_MEDIAN: r = (n % 2) ? vals[n / 2] : 0.5f * (vals[n / 2 - 1] + vals[n / 2]); break;
            case NAV_STAT_MIN:    r = vals[0]; break;
            case NAV_STAT_MAX:    r = vals[n - 1]; break;
            case NAV_STAT_RANGE:  r = vals[n - 1] - vals[0]; break;
            case NAV_STAT_SD: {
                double ss = 0;
                for (int i = 0; i < n; i++) ss += (vals[i] - mean) * (vals[i] - mean);
                r = (float)sqrt(ss / n);
                break;
            }
            default:              r = (float)mean; break;
        }
        snprintf(b, sizeof(b), "%.*f", tape_decimals(s, side), r);
    }
    static const char* const names[NAV_STAT_COUNT] = {"", "Avg", "Med", "Min", "Max", "Range", "SD"};
    // The value gets the room it needs; the name what's left ("..." if short)
    lv_coord_t vw = LV_MIN(text_w(b, &inter_16), gx2 - gx1);
    text(dc, gx2 - vw, ty, gx2, b, &inter_16, DIM_COL, LV_TEXT_ALIGN_RIGHT);
    char nm[8];
    fit_ellipsis(nm, sizeof(nm), names[stat], &inter_16, gx2 - gx1 - vw - 4);
    if (nm[0]) text(dc, gx1, ty, gx2 - vw - 4, nm, &inter_16, DIM_COL, LV_TEXT_ALIGN_LEFT);
}

// Waterfall graph of a tape's history between x gx1..gx2, y y1..y2: newest
// at the top, oldest at the bottom, value across (auto-scaled; the range is
// marked on a small axis at the top and the bottom, or the stat if one is
// chosen in place of the bottom one)
static void draw_tape_graph(lv_draw_ctx_t* dc, int s, int side, lv_coord_t gx1, lv_coord_t gx2,
                            lv_coord_t y1, lv_coord_t y2) {
    if (gx2 - gx1 < 24 || y2 - y1 < 80) return;
    const GraphHist& h = g_hist[s][side];
    const uint8_t opts = screen_configs[s].nav_graph_opts[side];
    const int stat = nav_graph_stat(opts);                  // shown in place of the bottom axis
    const lv_coord_t ay1 = y1 + 19, ay2 = y2 - 19;          // axis lines; labels outside them

    // Range of what's there, with a 10% margin
    float lo = INFINITY, hi = -INFINITY;
    for (int i = 0; i < h.count; i++) {
        float v = h.v[(h.head + GRAPH_PTS - i) % GRAPH_PTS];
        if (!isfinite(v)) continue;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    if (lo > hi) { lo = 0; hi = 1; }
    float m = (hi - lo) * 0.1f;
    if (m < 1e-3f) m = (fabsf(hi) > 1.0f ? fabsf(hi) * 0.05f : 0.5f);
    lo -= m; hi += m;

    // Background, axes and their end values
    fill(dc, gx1, ay1, gx2, ay2, lv_color_black(), LV_OPA_20);
    const int dp = tape_decimals(s, side);
    char blo[16], bhi[16];
    snprintf(blo, sizeof(blo), "%.*f", dp, lo);
    snprintf(bhi, sizeof(bhi), "%.*f", dp, hi);
    for (int k = 0; k < (stat ? 1 : 2); k++) {             // a stat replaces the bottom axis
        lv_coord_t ay = k ? ay2 : ay1;
        lv_coord_t ty = k ? ay2 + 1 : y1;                  // labels below / above the line
        line(dc, {gx1, ay}, {gx2, ay}, DIM_COL, 1);
        line(dc, {gx1, (lv_coord_t)(ay - 3)}, {gx1, (lv_coord_t)(ay + 3)}, DIM_COL, 1);
        line(dc, {gx2, (lv_coord_t)(ay - 3)}, {gx2, (lv_coord_t)(ay + 3)}, DIM_COL, 1);
        text(dc, gx1, ty, gx2, blo, &inter_16, DIM_COL, LV_TEXT_ALIGN_LEFT);
        text(dc, gx1, ty, gx2, bhi, &inter_16, DIM_COL, LV_TEXT_ALIGN_RIGHT);
    }

    // Grey guide lines down the graph: midway across the value axis, and at
    // the latest reading
    if (opts & NAV_GRAPH_CENTRE_LINE) {
        lv_coord_t x = (gx1 + gx2) / 2;
        line(dc, {x, ay1}, {x, ay2}, lv_color_make(0x70, 0x70, 0x70), 1);
    }
    if (opts & NAV_GRAPH_CURRENT_LINE) {
        for (int i = 0; i < h.count; i++) {
            float v = h.v[(h.head + GRAPH_PTS - i) % GRAPH_PTS];
            if (!isfinite(v)) continue;
            lv_coord_t x = (lv_coord_t)lroundf(gx1 + (v - lo) * (gx2 - gx1) / (hi - lo));
            line(dc, {x, ay1}, {x, ay2}, lv_color_make(0xB0, 0xB0, 0xB0), 1);
            break;
        }
    }

    // The line, broken where there was no data
    const char* hex = screen_configs[s].nav_graph_color[side];
    lv_color_t col = parse_hex_color(hex, lv_color_make(0x00, 0xE0, 0x40));
    const float dy = (float)(ay2 - ay1) / (GRAPH_PTS - 1);
    const float sx = (float)(gx2 - gx1) / (hi - lo);
    lv_point_t prev = {0, 0};
    bool have = false;
    for (int i = 0; i < h.count; i++) {
        float v = h.v[(h.head + GRAPH_PTS - i) % GRAPH_PTS];
        if (!isfinite(v)) { have = false; continue; }
        lv_point_t p = {(lv_coord_t)lroundf(gx1 + (v - lo) * sx), (lv_coord_t)lroundf(ay1 + i * dy)};
        if (have) line(dc, prev, p, col, 2);
        prev = p;
        have = true;
    }

    // The stat where the bottom axis labels would be
    if (stat) draw_tape_stat(dc, s, side, gx1, gx2, ay2 + 1);
}

extern "C" void nav_graph_sample(int s, int side, float value) {
    if (s < 0 || s >= NUM_SCREENS || side < 0 || side > 1) return;
    ScreenConfig* c = &screen_configs[s];
    if (!tape_history_wanted(c, side)) return;
    GraphHist& h = g_hist[s][side];
    uint32_t sig = graph_sig(s, side);
    if (sig != h.sig) { memset(&h, 0, sizeof(h)); h.sig = sig; }   // field or range changed
    uint8_t r = c->nav_graph_range[side];
    if (r > 5) r = 2;
    const uint32_t interval = (uint32_t)GRAPH_RANGE_S[r] * 1000u / GRAPH_PTS;
    const uint32_t now = millis();
    if (h.count && now - h.last_ms < interval) return;
    h.last_ms = now;
    h.head = (h.head + 1) % GRAPH_PTS;
    h.v[h.head] = value;
    if (h.count < GRAPH_PTS) h.count++;
    // Redraw the tape if it's built (the screen may not be shown)
    if (nav[s].created && nav[s].tape[side].obj) lv_obj_invalidate(nav[s].tape[side].obj);
}
static void tape_draw_cb(lv_event_t* e) {
    int code = (int)(intptr_t)lv_event_get_user_data(e);
    NavScreen& n = nav[code >> 1];
    const int side = code & 1;                    // 0 = left (scale on its right edge)
    Tape& t = n.tape[side];
    lv_obj_t* obj = lv_event_get_target(e);
    lv_draw_ctx_t* dc = lv_event_get_draw_ctx(e);
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    const lv_color_t W = lv_color_white(), K = lv_color_black();
    const lv_coord_t cy = a.y1 + t.cy_off;

    // Scale: `span` units over TAPE_H pixels, however tall the tape is
    const float v = t.has_value ? t.value : 0.0f;
    const float span = t.span > 0 ? t.span : 10.0f;
    const float ppu = TAPE_H / span;              // pixels per unit
    const float major = nice_ceil(span / 5.0f), minor = major / 2.0f;
    const int dec = major >= 0.999f ? 0 : major >= 0.0999f ? 1 : 2;
    const float v_top = v + (cy - a.y1) / ppu, v_bot = v - (a.y2 - cy) / ppu;
    long i0 = (long)floorf(v_bot / minor) - 1;
    long i1 = (long)ceilf(v_top / minor) + 1;
    if (i1 - i0 > 100) i1 = i0 + 100;             // can't happen (tape <= 2.3 x TAPE_H); just in case

    // Graph behind the tape and/or its stat (each if on): from the screen edge
    // to where the scale's numbers start, so they don't run under them. The
    // stat without the graph goes where it would be with it: at the bottom.
    const int scr = code >> 1;
    const bool graph_on = screen_configs[scr].nav_graph_on[side];
    if (tape_history_wanted(&screen_configs[scr], side)) {
        lv_coord_t lbl_w = 0;
        for (long i = i0; i <= i1; i++) {
            if (i % 2) continue;
            float tv = i * minor;
            lv_coord_t y = (lv_coord_t)lroundf(cy - (tv - v) * ppu);
            if (y < a.y1 - 20 || y > a.y2 + 20) continue;
            char buf[16];
            snprintf(buf, sizeof(buf), "%.*f", dec, fabsf(tv) < minor / 4 ? 0.0f : tv);
            lbl_w = LV_MAX(lbl_w, text_w(buf, &inter_24));
        }
        const lv_coord_t numbers = 16 + 6 + lbl_w + 6;   // ticks, gap, numbers, gap
        const lv_coord_t gx1 = side == 0 ? a.x1 + 4 : a.x1 + numbers;
        const lv_coord_t gx2 = side == 0 ? a.x2 - numbers : a.x2 - 4;
        if (graph_on) draw_tape_graph(dc, scr, side, gx1, gx2, a.y1 + 22, a.y2 - 2);
        else          draw_tape_stat(dc, scr, side, gx1, gx2, a.y2 - 20);
    }

    // Trend vector, under the ticks and figures: along the scale edge, from
    // the readout's point to where the value will be in 6 s
    if (t.trend.px) {
        lv_coord_t ty = cy - t.trend.px;
        lv_coord_t tx1 = side == 0 ? a.x2 - 10 : a.x1 + 3;
        fill(dc, tx1, LV_MIN(cy, ty), tx1 + 7, LV_MAX(cy, ty), TREND_COL);
    }

    for (long i = i0; i <= i1; i++) {
        float tv = i * minor;
        lv_coord_t y = (lv_coord_t)lroundf(cy - (tv - v) * ppu);
        if (y < a.y1 - 20 || y > a.y2 + 20) continue;
        bool is_major = (i % 2) == 0;
        lv_coord_t len = is_major ? 16 : 9;
        lv_point_t p1 = {(lv_coord_t)(side == 0 ? a.x2 - len : a.x1), y};
        lv_point_t p2 = {(lv_coord_t)(side == 0 ? a.x2 : a.x1 + len), y};
        line(dc, p1, p2, W, 2);
        if (is_major) {
            char buf[16];
            float shown = fabsf(tv) < minor / 4 ? 0.0f : tv;   // no "-0"
            snprintf(buf, sizeof(buf), "%.*f", dec, shown);
            if (side == 0) text(dc, a.x1 + 4, y - 14, a.x2 - len - 6, buf, &inter_24, W, LV_TEXT_ALIGN_RIGHT);
            else           text(dc, a.x1 + len + 6, y - 14, a.x2 - 4, buf, &inter_24, W, LV_TEXT_ALIGN_LEFT);
        }
    }

    // Label row at the top: name left, unit right
    fill(dc, a.x1, a.y1, a.x2, a.y1 + 21, K, LV_OPA_70);
    label_row(dc, a.x1 + 4, a.y1 + 1, a.x2 - 4, t.desc, t.unit, DIM_COL);

    // Readout box, pointing at the scale
    lv_coord_t bx1 = side == 0 ? a.x1 + 2 : a.x1 + 14;
    lv_coord_t bx2 = side == 0 ? a.x2 - 14 : a.x2 - 2;
    lv_coord_t tip = side == 0 ? a.x2 - 1 : a.x1 + 1;
    readout_box(dc, bx1, cy - TAPE_BOX_H / 2, bx2, cy + TAPE_BOX_H / 2, tip);
    readout_text(dc, bx1 + 4, bx2 - 4, cy, t.text, t.fresh ? t.color : AMBER_COL);
}

// ── Heading tape ─────────────────────────────────────────────────────────
static void hdg_draw_cb(lv_event_t* e) {
    const int scr = (int)(intptr_t)lv_event_get_user_data(e);
    NavScreen& n = nav[scr];
    Tape& t = n.hdg;
    lv_obj_t* obj = lv_event_get_target(e);
    lv_draw_ctx_t* dc = lv_event_get_draw_ctx(e);
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    const lv_color_t W = lv_color_white(), K = lv_color_black();
    const lv_coord_t cx = (a.x1 + a.x2 + 1) / 2;
    const float hv = t.has_value ? t.value : 0.0f;

    // Trend vector, under the ticks and figures: where the heading will be
    // in 6 s (nav_display_set_heading works out its length)
    if (t.trend.px) {
        lv_coord_t tx = cx + t.trend.px;
        fill(dc, LV_MIN(cx, tx), a.y1 + 3, LV_MAX(cx, tx), a.y1 + 10, TREND_COL);
    }

    // Ticks along the top every 5°, numbered every 10° (N / E / S / W at the
    // cardinal points)
    const float half = (a.x2 - a.x1) / 2.0f / HDG_PPD;
    int d0 = (int)floorf((hv - half) / 5.0f) * 5 - 5;
    int d1 = (int)ceilf(hv + half) + 5;
    for (int d = d0; d <= d1; d += 5) {
        lv_coord_t x = (lv_coord_t)lroundf(cx + (d - hv) * HDG_PPD);
        int norm = ((d % 360) + 360) % 360;
        bool is_major = norm % 10 == 0;
        line(dc, {x, a.y1}, {x, (lv_coord_t)(a.y1 + (is_major ? 14 : 8))}, W, 2);
        if (!is_major) continue;
        if (norm % 90 == 0) {
            static const char* const card[4] = {"N", "E", "S", "W"};
            text(dc, x - 20, a.y1 + 16, x + 20, card[norm / 90], &inter_24, AMBER_COL, LV_TEXT_ALIGN_CENTER);
        } else {
            char buf[8];
            snprintf(buf, sizeof(buf), "%03d", norm);
            text(dc, x - 24, a.y1 + 20, x + 24, buf, &inter_16, W, LV_TEXT_ALIGN_CENTER);
        }
    }

    // Name, bottom left (shortened with "..." if long)
    if (t.desc[0]) {
        char d[48];
        fit_ellipsis(d, sizeof(d), t.desc, &inter_16, 240 - 10);
        lv_coord_t w = text_w(d, &inter_16) + 12;
        fill(dc, a.x1, a.y2 - 21, a.x1 + w, a.y2, K, LV_OPA_70);
        text(dc, a.x1 + 6, a.y2 - 20, a.x1 + w - 4, d, &inter_16, DIM_COL, LV_TEXT_ALIGN_LEFT);
    }

    // Readout box with a pointer up to the scale. Always the large font, in a
    // box of fixed width: wide enough for the widest heading with the chosen
    // decimals ("360°", "360.0°"...), so it doesn't change size as it turns.
    lv_coord_t half_w = 64;
    {
        int dp = screen_value_decimals(&screen_configs[scr], NAV_HEADING);
        if (dp < 0) dp = 0;
        static const char* const widest[] = {"360", "000", "888"};   // digits differ in width
        for (const char* w : widest) {
            char b[16];
            snprintf(b, sizeof(b), "%s%s%.*s\xC2\xB0", w, dp ? "." : "", dp, "0000");
            half_w = LV_MAX(half_w, text_w(b, &inter_48) / 2 + 12);
        }
    }
    lv_coord_t bx1 = cx - half_w, bx2 = cx + half_w, by1 = a.y1 + 16, by2 = a.y2 - 2;
    lv_point_t p[3] = {{(lv_coord_t)(cx - 10), (lv_coord_t)(by1 + 1)}, {(lv_coord_t)(cx + 10), (lv_coord_t)(by1 + 1)},
                       {cx, (lv_coord_t)(a.y1 + 1)}};
    poly(dc, p, 3, W);
    readout_box(dc, bx1, by1, bx2, by2, 0);
    text(dc, bx1 + 4, (by1 + by2) / 2 - 30, bx2 - 4, t.text, &inter_48,
         t.fresh ? t.color : AMBER_COL, LV_TEXT_ALIGN_CENTER);
}

// ── Attitude sources and the Set Level button ───────────────────────────
extern "C" int nav_read_attitude(int s, float* pitch_deg, float* roll_deg) {
    float out[2] = {NAN, NAN};
    if (s >= 0 && s < NUM_SCREENS) {
        for (int k = 0; k < 2; k++) {
            String path = String(screen_configs[s].nav_att_path[k]);
            if (path.length() == 0 || path == "0") continue;
            float v = get_fresh_value_by_path(path, NAV_STALE_MS);
            if (isnan(v)) continue;
            String unit = get_sensor_unit_by_path(path);
            out[k] = convert_unit(v, unit, path, unit);   // rad → degrees
        }
    }
    *pitch_deg = out[0];
    *roll_deg = out[1];
    return !isnan(out[0]) || !isnan(out[1]);
}

static const lv_color_t SET_BTN_COL = LV_COLOR_MAKE(0x20, 0x20, 0x20);
static const lv_color_t SET_BTN_OK  = LV_COLOR_MAKE(0x20, 0xB0, 0x40);

// Back to the normal colour after the green "done" flash
static void set_btn_restore_cb(lv_timer_t* t) {
    lv_obj_t* btn = (lv_obj_t*)t->user_data;
    for (int s = 0; s < NUM_SCREENS; s++)      // the screen may have been rebuilt since
        if (nav[s].created && nav[s].set_btn == btn)
            lv_obj_set_style_bg_color(btn, SET_BTN_COL, 0);
    lv_timer_del(t);
}

// ── "Set level?" popup ───────────────────────────────────────────────────
// The Set button is easy to brush when swiping between screens, so it asks
// first. The popup is built with the screen and shown / hidden, never
// deleted on its own: it goes with the screen's root, so nothing can point
// at a deleted popup.
#define CONFIRM_TIMEOUT_MS  10000
#define CONFIRM_W           480
#define CONFIRM_H           264
#define CONFIRM_BTN_W       190
#define CONFIRM_BTN_H       64

static void confirm_hide(int s) {
    NavScreen& n = nav[s];
    if (n.confirm_timer) { lv_timer_del(n.confirm_timer); n.confirm_timer = NULL; }
    if (n.confirm) lv_obj_add_flag(n.confirm, LV_OBJ_FLAG_HIDDEN);
}

static void confirm_timeout_cb(lv_timer_t* t) {
    confirm_hide((int)(intptr_t)t->user_data);     // deletes this timer
}

// The popup is going with the screen: stop its timer
static void confirm_deleted_cb(lv_event_t* e) {
    NavScreen& n = nav[(int)(intptr_t)lv_event_get_user_data(e)];
    if (n.confirm_timer) { lv_timer_del(n.confirm_timer); n.confirm_timer = NULL; }
    n.confirm = NULL;
    n.confirm_vals = NULL;
}

// Cancel button, or a tap anywhere outside the box
static void confirm_cancel_cb(lv_event_t* e) {
    confirm_hide((int)(intptr_t)lv_event_get_user_data(e));
}

// Set level: the pitch and roll now (not when the popup opened) become level
static void confirm_ok_cb(lv_event_t* e) {
    int s = (int)(intptr_t)lv_event_get_user_data(e);
    confirm_hide(s);
    float p, r;
    if (!nav_read_attitude(s, &p, &r)) {           // the data went away while asking
        Serial.println("[NAV] Set level: no attitude data, not changed");
        return;
    }
    attitude_set_level_from(p, r, screen_configs[s].nav_att_path[0], screen_configs[s].nav_att_path[1]);
    lv_obj_set_style_bg_color(nav[s].set_btn, SET_BTN_OK, 0);
    lv_timer_create(set_btn_restore_cb, 1000, nav[s].set_btn);
}

static void confirm_show(int s) {
    NavScreen& n = nav[s];
    if (!n.confirm) return;
    char buf[64];
    if (n.att_valid)
        snprintf(buf, sizeof(buf), "Now: pitch %+.1f\xC2\xB0   roll %+.1f\xC2\xB0", n.pitch, n.roll);
    else
        buf[0] = '\0';
    lv_label_set_text(n.confirm_vals, buf);
    lv_obj_clear_flag(n.confirm, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(n.confirm);
    if (n.confirm_timer) lv_timer_reset(n.confirm_timer);
    else n.confirm_timer = lv_timer_create(confirm_timeout_cb, CONFIRM_TIMEOUT_MS, (void*)(intptr_t)s);
}

// Tap: ask before making the current pitch and roll level
static void set_btn_cb(lv_event_t* e) {
    int s = (int)(intptr_t)lv_event_get_user_data(e);
    if (s < 0 || s >= NUM_SCREENS || !nav[s].created) return;
    float p, r;
    if (!nav_read_attitude(s, &p, &r)) return;     // nothing to level against
    confirm_show(s);
}

// ── Create / destroy ─────────────────────────────────────────────────────
static lv_obj_t* plain_obj(lv_obj_t* parent, int x, int y, int w, int h) {
    lv_obj_t* o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);   // swipes go through
    return o;
}

static lv_obj_t* small_label(lv_obj_t* parent, int x, int y, int w, const lv_font_t* f,
                             lv_color_t c, lv_text_align_t align) {
    lv_obj_t* l = lv_label_create(parent);
    lv_label_set_text(l, "");
    lv_label_set_long_mode(l, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(l, w);
    lv_obj_set_pos(l, x, y);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_obj_set_style_text_align(l, align, 0);
    return l;
}

// Value fonts, largest first, and each one's size in px
static const lv_font_t* const FIELD_FONTS[] = {&inter_48, &inter_32, &inter_24, &inter_16, &inter_12};
static const int FIELD_FONT_COUNT = sizeof(FIELD_FONTS) / sizeof(FIELD_FONTS[0]);
static int font_px(const lv_font_t* f) {
    return f == &inter_48 ? 48 : f == &inter_32 ? 32 : f == &inter_24 ? 24 : f == &inter_16 ? 16 : 12;
}

// Set a field's value: in its font, or the largest smaller one that fits
// (cut short with ".." if none does), with the digits centred in the space
// below the label row
static void set_field_value(Field& f, const char* txt) {
    lv_coord_t max_w = f.w - 12;
    const lv_font_t* font = FIELD_FONTS[FIELD_FONT_COUNT - 1];
    bool started = false;
    for (const lv_font_t* c : FIELD_FONTS) {
        if (c == f.font) started = true;
        if (!started) continue;
        font = c;
        if (f.fixed || text_w(txt, c) <= max_w) break;      // fixed: the chosen font, always
    }
    char buf[32];
    if (f.fixed) snprintf(buf, sizeof(buf), "%s", txt);    // as it is (the label clips anything wider)
    else value_fit_text(buf, sizeof(buf), txt, font, max_w);
    if (lv_obj_get_style_text_font(f.val, 0) != font) lv_obj_set_style_text_font(f.val, font, 0);
    lv_label_set_text(f.val, buf);
    // Digits run from the baseline up about 0.73 em
    int cap = (font_px(font) * 73) / 100;
    int digit_top = (font->line_height - font->base_line) - cap;
    lv_obj_set_y(f.val, f.y + LABEL_H + (f.h - LABEL_H - cap) / 2 - digit_top);
}

// Label row of a field: the unit as wide as it needs (up to half the row),
// the name in the rest, shortened with "..." by LVGL if too long
static void layout_label_row(Field& f) {
    lv_coord_t row_w = f.w - 12;
    lv_coord_t uw = f.unit_text[0] ? LV_MIN(text_w(f.unit_text, &inter_16), row_w / 2) : 0;
    lv_obj_set_width(f.unit, LV_MAX(uw, 1));
    lv_obj_set_x(f.unit, f.x + 6 + row_w - uw);
    lv_obj_set_width(f.desc, LV_MAX(row_w - uw - (uw ? 6 : 0), 1));
}

// A small readout: label row, value below. overlay: see-through, on the
// attitude indicator.
static void make_field(lv_obj_t* parent, Field& f, int x, int y, int w, int h,
                       bool overlay, lv_color_t val_col, const lv_font_t* font) {
    f.x = x; f.y = y; f.w = w; f.h = h; f.font = font;
    f.fixed = overlay;                 // corner overlays keep their size's font
    f.box = plain_obj(parent, x, y, w, h);
    lv_obj_set_style_radius(f.box, overlay ? 8 : 6, 0);
    if (overlay) {
        lv_obj_set_style_bg_color(f.box, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(f.box, LV_OPA_30, 0);
    } else {
        lv_obj_set_style_bg_color(f.box, lv_color_make(0x14, 0x14, 0x14), 0);
        lv_obj_set_style_bg_opa(f.box, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(f.box, lv_color_make(0x50, 0x50, 0x50), 0);
        lv_obj_set_style_border_width(f.box, 1, 0);
    }
    lv_color_t lbl_col = overlay ? lv_color_white() : DIM_COL;
    f.desc = small_label(parent, x + 6, y + 3, w - 12, &inter_16, lbl_col, LV_TEXT_ALIGN_LEFT);
    lv_label_set_long_mode(f.desc, LV_LABEL_LONG_DOT);     // "..." when too long
    lv_obj_set_height(f.desc, LABEL_H);
    f.unit = small_label(parent, x + w - 6, y + 3, 1, &inter_16, lbl_col, LV_TEXT_ALIGN_RIGHT);
    f.val  = small_label(parent, x + 6, y + LABEL_H, w - 12, font, val_col, LV_TEXT_ALIGN_CENTER);
    set_field_value(f, "--");
    layout_label_row(f);
}

static lv_obj_t* confirm_button(lv_obj_t* parent, const char* txt, lv_color_t col,
                                lv_align_t align, lv_coord_t x_ofs, int s, lv_event_cb_t cb) {
    lv_obj_t* b = plain_obj(parent, 0, 0, CONFIRM_BTN_W, CONFIRM_BTN_H);
    lv_obj_align(b, align, x_ofs, -20);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_radius(b, 10, 0);
    lv_obj_set_style_bg_color(b, col, 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(b, lv_color_white(), 0);
    lv_obj_set_style_border_width(b, 2, 0);
    lv_obj_set_style_border_width(b, 4, LV_STATE_PRESSED);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, (void*)(intptr_t)s);
    lv_obj_t* l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &inter_24, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
    return b;
}

// Built hidden. A full-screen dimmed layer under the box catches every touch,
// so a swipe can't change screen or press anything behind it while it's up.
static void confirm_build(int s, lv_obj_t* root) {
    NavScreen& n = nav[s];
    n.confirm = plain_obj(root, 0, 0, UI_SCR_W, UI_SCR_H);
    lv_obj_add_flag(n.confirm, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_bg_color(n.confirm, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(n.confirm, LV_OPA_60, 0);
    lv_obj_add_event_cb(n.confirm, confirm_cancel_cb, LV_EVENT_CLICKED, (void*)(intptr_t)s);
    lv_obj_add_event_cb(n.confirm, confirm_deleted_cb, LV_EVENT_DELETE, (void*)(intptr_t)s);

    // The box: clickable so a tap on it (not a button) doesn't cancel
    lv_obj_t* box = plain_obj(n.confirm, 0, 0, CONFIRM_W, CONFIRM_H);
    lv_obj_center(box);
    lv_obj_add_flag(box, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_radius(box, 16, 0);
    lv_obj_set_style_bg_color(box, lv_color_make(0x18, 0x18, 0x18), 0);
    lv_obj_set_style_bg_opa(box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(box, lv_color_white(), 0);
    lv_obj_set_style_border_width(box, 2, 0);

    lv_obj_t* title = small_label(box, 20, 16, CONFIRM_W - 40, &inter_32, lv_color_white(), LV_TEXT_ALIGN_CENTER);
    lv_label_set_text(title, "Set level?");
    lv_obj_t* body = small_label(box, 20, 64, CONFIRM_W - 40, &inter_24, lv_color_white(), LV_TEXT_ALIGN_CENTER);
    lv_label_set_long_mode(body, LV_LABEL_LONG_WRAP);
    lv_label_set_text(body, "Zero pitch and roll at\nthe current reading?");
    n.confirm_vals = small_label(box, 20, 128, CONFIRM_W - 40, &inter_24, DIM_COL, LV_TEXT_ALIGN_CENTER);

    // Cancel on the left, Set on the right: neither sits over the Set Level
    // button, so a second accidental tap there lands outside and cancels
    confirm_button(box, "Cancel", lv_color_make(0x50, 0x50, 0x50), LV_ALIGN_BOTTOM_LEFT, 20, s, confirm_cancel_cb);
    confirm_button(box, "Set level", SET_BTN_OK, LV_ALIGN_BOTTOM_RIGHT, -20, s, confirm_ok_cb);
}

extern "C" void nav_display_destroy(int s) {
    if (s < 0 || s >= NUM_SCREENS || !nav[s].created) return;
    if (nav[s].root) lv_obj_del(nav[s].root);
    memset(&nav[s], 0, sizeof(nav[s]));
    lv_obj_t* bg = bg_img_obj(s);
    if (bg) lv_obj_clear_flag(bg, LV_OBJ_FLAG_HIDDEN);
}

extern "C" void nav_display_create(int s) {
    if (s < 0 || s >= NUM_SCREENS) return;
    nav_display_destroy(s);
    lv_obj_t* scr = ui_screen_obj(s);
    if (!scr) return;
    lv_obj_t* bg = bg_img_obj(s);
    if (bg) lv_obj_add_flag(bg, LV_OBJ_FLAG_HIDDEN);

    NavScreen& n = nav[s];
    ScreenConfig* cfg = &screen_configs[s];
    const lv_color_t white = lv_color_white();

    // Which parts are shown ("", "0" or "None" = None)
    auto shown = [&](int k) {
        const char* p = nav_field_path(cfg, k);
        if (!p) return false;
        while (*p == ' ') p++;
        return p[0] != '\0' && strcmp(p, "0") != 0 && strcasecmp(p, "none") != 0;
    };
    const bool hdg_on = shown(NAV_HEADING);
    // Height of the attitude indicator and side columns: down to the heading
    // tape, or to the bottom of the screen without it
    const int body_h = hdg_on ? ADI_H : UI_SCR_H - 2 * GAP;
    const int adi_cy = ADI_Y + body_h / 2;
    const int low_y  = ADI_Y + body_h - BOX_H;     // lower readouts

    n.root = plain_obj(scr, 0, 0, UI_SCR_W, UI_SCR_H);
    lv_obj_set_style_bg_color(n.root, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(n.root, LV_OPA_COVER, 0);

    // Attitude indicator: rounded corners clip what's drawn inside
    n.adi = plain_obj(n.root, ADI_X, ADI_Y, ADI_W, body_h);
    lv_obj_set_style_bg_color(n.adi, SKY_COL, 0);
    lv_obj_set_style_bg_opa(n.adi, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(n.adi, ADI_RADIUS, 0);
    lv_obj_set_style_clip_corner(n.adi, true, 0);
    lv_obj_add_event_cb(n.adi, adi_draw_cb, LV_EVENT_DRAW_MAIN, (void*)(intptr_t)s);

    // Set Level: a plain round button at the bottom middle (on the ground).
    // The rest of the screen isn't clickable, so swipes still work.
    n.set_btn = plain_obj(n.root, ADI_X + (ADI_W - SET_BTN_D) / 2,
                          ADI_Y + body_h - SET_BTN_INSET - SET_BTN_D, SET_BTN_D, SET_BTN_D);
    lv_obj_add_flag(n.set_btn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(n.set_btn, 10);       // easier to hit
    lv_obj_set_style_radius(n.set_btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(n.set_btn, SET_BTN_COL, 0);
    lv_obj_set_style_bg_opa(n.set_btn, LV_OPA_70, 0);
    lv_obj_set_style_bg_opa(n.set_btn, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_style_border_color(n.set_btn, lv_color_white(), 0);
    lv_obj_set_style_border_width(n.set_btn, 2, 0);
    lv_obj_set_style_border_width(n.set_btn, 4, LV_STATE_PRESSED);
    lv_obj_add_event_cb(n.set_btn, set_btn_cb, LV_EVENT_CLICKED, (void*)(intptr_t)s);

    // Side tapes, into the space of a readout above or below that's set to None
    for (int side = 0; side < 2; side++) {
        Tape& t = n.tape[side];
        if (!shown(side == 0 ? NAV_LEFT_TAPE : NAV_RIGHT_TAPE)) continue;
        bool top_on = shown(side == 0 ? NAV_LEFT_TOP : NAV_RIGHT_TOP);
        bool bot_on = shown(side == 0 ? NAV_LEFT_BOTTOM : NAV_RIGHT_BOTTOM);
        int y1 = top_on ? TAPE_Y : ADI_Y;
        int y2 = bot_on ? low_y - GAP : ADI_Y + body_h;
        t.cy_off = (lv_coord_t)(adi_cy - y1);
        t.obj = plain_obj(n.root, side == 0 ? L_X : R_X, y1, COL_W, y2 - y1);
        lv_obj_set_style_bg_color(t.obj, TAPE_COL, 0);
        lv_obj_set_style_bg_opa(t.obj, LV_OPA_COVER, 0);
        lv_obj_add_event_cb(t.obj, tape_draw_cb, LV_EVENT_DRAW_MAIN, (void*)(intptr_t)(s * 2 + side));
        t.color = parse_hex_color(nav_field_color(cfg, side == 0 ? NAV_LEFT_TAPE : NAV_RIGHT_TAPE), white);
        copy_str(t.text, sizeof(t.text), "--");
    }

    // Heading tape
    if (hdg_on) {
        n.hdg.obj = plain_obj(n.root, HDG_X, HDG_Y, HDG_W, HDG_H);
        lv_obj_set_style_bg_color(n.hdg.obj, TAPE_COL, 0);
        lv_obj_set_style_bg_opa(n.hdg.obj, LV_OPA_COVER, 0);
        lv_obj_add_event_cb(n.hdg.obj, hdg_draw_cb, LV_EVENT_DRAW_MAIN, (void*)(intptr_t)s);
        n.hdg.color = parse_hex_color(nav_field_color(cfg, NAV_HEADING), white);
        copy_str(n.hdg.text, sizeof(n.hdg.text), "--");
    }

    // Small readouts above and below the tapes
    for (int k = NAV_LEFT_TOP; k <= NAV_RIGHT_BOTTOM; k++) {
        if (!shown(k)) continue;
        int i = field_slot(k);
        int x = (i < 2) ? L_X : R_X;
        int y = (i % 2 == 0) ? ADI_Y : low_y;
        make_field(n.root, n.field[i], x, y, COL_W, BOX_H, false,
                   parse_hex_color(nav_field_color(cfg, k), white), &inter_48);
    }
    // Corner overlays on the attitude indicator (above it, so drawn on top)
    for (int k = NAV_ADI_TL; k <= NAV_ADI_BR; k++) {
        if (!shown(k)) continue;
        bool right = (k == NAV_ADI_TR || k == NAV_ADI_BR);
        bool bottom = (k == NAV_ADI_BL || k == NAV_ADI_BR);
        uint8_t sz = cfg->nav_corner_size[k - NAV_ADI_TL];
        const CornerSize& cs = CORNER_SIZES[sz < 3 ? sz : 0];
        int x = right ? ADI_X + ADI_W - CORNER_INSET - cs.w : ADI_X + CORNER_INSET;
        int y = bottom ? ADI_Y + body_h - CORNER_INSET - cs.h : ADI_Y + CORNER_INSET;
        make_field(n.root, n.field[field_slot(k)], x, y, cs.w, cs.h, true,
                   parse_hex_color(nav_field_color(cfg, k), white), cs.font);
    }
    lv_obj_move_foreground(n.set_btn);              // keep the button on top
    confirm_build(s, n.root);                       // ...and its popup above that

    // Log what was built, to check the settings took effect
    {
        char built[NAV_FIELD_COUNT + 1];
        for (int k = 0; k < NAV_FIELD_COUNT; k++) built[k] = shown(k) ? 'Y' : '-';
        built[NAV_FIELD_COUNT] = '\0';
        Serial.printf("[NAV] s=%d parts (tapes L R, heading, readouts LT LB RT RB, corners TL TR BL BR): %s\n",
                      s, built);
    }

    static uint32_t builds = 0;
    n.build_id = ++builds;
    n.att_valid = false;
    n.created = true;
    Serial.printf("[NAV] Created on screen %d\n", s);
}

extern "C" uint32_t nav_display_build_id(int s) {
    return (s >= 0 && s < NUM_SCREENS && nav[s].created) ? nav[s].build_id : 0;
}

// ── Updates ──────────────────────────────────────────────────────────────
extern "C" void nav_display_set_attitude(int s, float pitch_deg, float roll_deg, int valid) {
    if (s < 0 || s >= NUM_SCREENS || !nav[s].created) return;
    NavScreen& n = nav[s];
    if (isnan(pitch_deg) || isnan(roll_deg)) valid = 0;
    bool v = valid != 0;
    // Redraw only for a change of about a pixel on the glass. The indicator is
    // the biggest area on any screen (~365 KB), and each redraw is copied into
    // the PSRAM frame buffer while the panel's DMA is reading it, so needless
    // redraws (sensor noise on a still boat) show up as background flicker.
    // Pitch: PPD px/deg, so 0.15 deg ~ 1.2 px. Roll: the horizon's ends are
    // ~238 px out, so 0.25 deg ~ 1 px there. Compared with the last value
    // drawn, so slow drift still gets drawn once it adds up.
    if (v == n.att_valid && (!v || (fabsf(pitch_deg - n.pitch) < 0.15f && fabsf(roll_deg - n.roll) < 0.25f)))
        return;
    n.att_valid = v;
    if (v) { n.pitch = pitch_deg; n.roll = roll_deg; }
    lv_obj_invalidate(n.adi);
}

extern "C" void nav_display_set_tape(int s, int side, float value, float range,
                                     const char* unit, const char* desc, const char* text) {
    if (s < 0 || s >= NUM_SCREENS || !nav[s].created || side < 0 || side > 1) return;
    Tape& t = nav[s].tape[side];
    if (!t.obj) return;                          // set to None
    bool changed = false;
    bool fresh = !isnan(value);

    // Span: fixed, or automatic with some hysteresis so it doesn't flick
    // between scales when the value sits near a boundary
    float span = t.span;
    if (range > 0) span = range;
    else if (fresh) {
        float av = fabsf(value);
        if (span <= 0 || av > span || av < span / 2.5f) span = nice_ceil(av > 1.0f ? av : 1.0f);
    } else if (span <= 0) span = 10.0f;
    if (span != t.span) { t.span = span; changed = true; }

    if (fresh) {
        float ppu = TAPE_H / t.span;
        if (!t.has_value || fabsf(value - t.value) * ppu >= 0.5f) { t.value = value; changed = true; }
        t.has_value = true;
    }
    if (fresh != t.fresh) { t.fresh = fresh; changed = true; }

    // Trend vector, up for rising. A step of more than the tape's span (a
    // change of source; an angle wrapping round) restarts it.
    const float rate = trend_update(t.trend, value, fresh, false, t.span);
    lv_coord_t px = 0;
    if (!isnan(rate)) {
        const float up = t.cy_off - 24.0f;                                // to the label row
        const float down = lv_obj_get_height(t.obj) - t.cy_off - 4.0f;    // to the bottom
        float p = fmaxf(-down, fminf(up, rate * TREND_S * TAPE_H / t.span));
        if (fabsf(p) >= TREND_MIN_PX) px = (lv_coord_t)lroundf(p);
    }
    if (px != t.trend.px) { t.trend.px = px; changed = true; }

    char buf[24];
    if (text) copy_str(buf, sizeof(buf), text);
    else format_value_text(buf, sizeof(buf), value, unit, desc,
                           screen_value_decimals(&screen_configs[s], side == 0 ? NAV_LEFT_TAPE : NAV_RIGHT_TAPE));
    if (strcmp(buf, t.text)) { copy_str(t.text, sizeof(t.text), buf); changed = true; }
    if (strcmp(unit ? unit : "", t.unit)) { copy_str(t.unit, sizeof(t.unit), unit); changed = true; }
    if (strcmp(desc ? desc : "", t.desc)) { copy_str(t.desc, sizeof(t.desc), desc); changed = true; }
    if (changed) lv_obj_invalidate(t.obj);
}

extern "C" void nav_display_set_motion(int s, float speed_mps, float heading_deg) {
    if (s < 0 || s >= NUM_SCREENS || !nav[s].created) return;
    NavScreen& n = nav[s];
    if ((screen_configs[s].nav_grid & (NAV_GRID_ON | NAV_GRID_MOVE)) != (NAV_GRID_ON | NAV_GRID_MOVE)) return;
    // The heading tape's heading if it has one (the screen's chosen source)
    if (n.hdg.obj && n.hdg.fresh) heading_deg = n.hdg.value;
    if (!isnan(heading_deg)) n.grid_hdg = heading_deg;
    const uint32_t now = millis();
    float dt = n.grid_ms ? (now - n.grid_ms) / 1000.0f : 0.0f;
    if (dt > 0.5f) dt = 0.0f;                   // after a gap: don't jump
    n.grid_ms = now;
    if (!isnan(speed_mps) && speed_mps > 0.0f && dt > 0.0f) {
        float d = speed_mps * dt / (GRID_TILE_M * nav_grid_tile_pct(&screen_configs[s]) / 100.0f);   // tiles moved
        n.grid_e += d * sinf(DEG2RAD(n.grid_hdg));
        n.grid_n += d * cosf(DEG2RAD(n.grid_hdg));
        n.grid_e -= floorf(n.grid_e);           // only the place within the tile matters
        n.grid_n -= floorf(n.grid_n);
    }
    // Redraw once it has moved about a pixel near the bottom of the box (but
    // not more often than GRID_REDRAW_MS: the indicator is the biggest thing
    // on the screen to redraw)
    if (now - n.grid_drawn_ms < GRID_REDRAW_MS) return;
    float de = fabsf(n.grid_e - n.grid_drawn_e), dn = fabsf(n.grid_n - n.grid_drawn_n);
    if (de > 0.5f) de = 1.0f - de;             // across the tile's edge
    if (dn > 0.5f) dn = 1.0f - dn;
    float dh = fabsf(n.grid_hdg - n.grid_drawn_hdg);
    if (dh > 180.0f) dh = 360.0f - dh;
    if (de + dn >= 0.003f || dh >= 0.2f) lv_obj_invalidate(n.adi);
}

extern "C" void nav_display_set_heading(int s, float heading_deg, const char* desc) {
    if (s < 0 || s >= NUM_SCREENS || !nav[s].created) return;
    Tape& t = nav[s].hdg;
    if (!t.obj) return;                          // set to None
    bool changed = false;
    bool fresh = !isnan(heading_deg);
    char buf[24];
    if (fresh) {
        heading_deg = fmodf(heading_deg, 360.0f);
        if (heading_deg < 0) heading_deg += 360.0f;
        // About a pixel of tape movement (HDG_PPD px/deg); the readout text
        // is compared separately below. Shortest way round, so 359.9 -> 0.1
        // counts as 0.2 deg, not 359.8.
        float dh = fabsf(heading_deg - t.value);
        if (dh > 180.0f) dh = 360.0f - dh;
        if (!t.has_value || dh >= 0.2f) { t.value = heading_deg; changed = true; }
        t.has_value = true;
        // Whole degrees, 3 digits ("045°"), unless decimals are chosen
        int dp = screen_value_decimals(&screen_configs[s], NAV_HEADING);
        if (dp <= 0) snprintf(buf, sizeof(buf), "%03d\xC2\xB0", ((int)lroundf(heading_deg)) % 360);
        else {
            float shown = heading_deg;
            float top = 360.0f - 0.5f * powf(10.0f, (float)-dp);   // would round up to 360
            if (shown >= top) shown = 0.0f;
            snprintf(buf, sizeof(buf), "%0*.*f\xC2\xB0", 4 + dp, dp, shown);
        }
    } else {
        copy_str(buf, sizeof(buf), "--");
    }

    // Trend vector: the rate of turn (+ = to starboard)
    const float rate = trend_update(t.trend, heading_deg, fresh, true, INFINITY);
    lv_coord_t px = 0;
    if (!isnan(rate) && fabsf(rate * TREND_S) >= TREND_MIN) {
        const float max_px = lv_obj_get_width(t.obj) / 2.0f - 4.0f;   // to the tape's edge at most
        px = (lv_coord_t)lroundf(fmaxf(-max_px, fminf(max_px, rate * TREND_S * HDG_PPD)));
    }
    if (px != t.trend.px) { t.trend.px = px; changed = true; }

    if (fresh != t.fresh) { t.fresh = fresh; changed = true; }
    if (strcmp(buf, t.text)) { copy_str(t.text, sizeof(t.text), buf); changed = true; }
    if (strcmp(desc ? desc : "", t.desc)) { copy_str(t.desc, sizeof(t.desc), desc); changed = true; }
    if (changed) lv_obj_invalidate(t.obj);
}

extern "C" void nav_display_set_field(int s, int field, const char* txt,
                                      const char* unit, const char* desc) {
    if (s < 0 || s >= NUM_SCREENS || !nav[s].created) return;
    int k = field_slot(field);
    if (k < 0) return;
    Field& f = nav[s].field[k];
    if (!f.box) return;                          // set to None
    if (!txt) txt = "--";
    if (!unit) unit = "";
    if (!desc) desc = "";
    if (strcmp(txt, f.text)) {
        set_field_value(f, txt);
        copy_str(f.text, sizeof(f.text), txt);
    }
    bool relayout = false;
    if (strcmp(unit, f.unit_text)) {
        lv_label_set_text(f.unit, unit);
        copy_str(f.unit_text, sizeof(f.unit_text), unit);
        relayout = true;
    }
    if (strcmp(desc, f.desc_text)) { lv_label_set_text(f.desc, desc); copy_str(f.desc_text, sizeof(f.desc_text), desc); }
    if (relayout) layout_label_row(f);
}
