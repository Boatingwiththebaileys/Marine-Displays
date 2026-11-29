// dial_display.cpp — Dial screens (see dial_display.h).
//
// Each dial is one LVGL object drawn by a DRAW_MAIN callback. When the needle
// moves only the areas around its old and new positions (and the value in the
// middle) are invalidated, so a reading doesn't redraw the whole dial. The
// field name, the highest / lowest values and the Reset button are ordinary
// objects beside it.
//
// The same drawing serves one big dial (Dial) or two smaller ones side by
// side (Dual Dial): every size is worked out from the dial's centre and
// outer radius (Geo).
//
// The panel's pixels are wider than tall (UI_PX_ASPECT_X in ui.h): x distances
// are scaled by it so the dial is round on the glass. That's why the face,
// rings and bands are drawn as rows and quads rather than LVGL arcs, which are
// round in pixels.

#include "dial_display.h"
#include "psram_alloc.h"
#include "screen_config_c_api.h"
#include "ui.h"
#include "value_label.h"
#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define AX          UI_PX_ASPECT_X
#define DEG2RAD(d)  ((d) * 0.017453293f)
#define PEAK_GAP    2                      // peak markers: point this far outside the rim...
#define PEAK_LEN    15                     // ...this long
#define RESET_D     36                     // round Reset button (as the Navigation screen's Set Level)

// Layouts (800 x 480)
#define ONE_R       214                    // one dial: outer radius, centred
#define ONE_SIDE_W  136                    // text columns either side
#define TWO_R       176                    // two dials, each centred in its half
#define TWO_CY      256                    // ...a little low, for the name above

static const lv_color_t DIM_COL = LV_COLOR_MAKE(0xA0, 0xA0, 0xA0);
static const lv_color_t BTN_COL = LV_COLOR_MAKE(0x20, 0x20, 0x20);

// ── Peaks: the highest and lowest since Reset was pressed (or start-up).
// Kept apart from the screen objects, so they're collected while the screen
// is out of sight (and survive it being rebuilt). ──────────────────────────
typedef struct {
    float lo, hi;                     // NAN = none since the reset
} Peaks;
static Peaks (*peaks)[2] = psram_array<Peaks[2]>(NUM_SCREENS);
static bool peaks_ready = false;

static void peaks_init() {
    if (peaks_ready) return;
    for (int s = 0; s < NUM_SCREENS; s++)
        for (int u = 0; u < 2; u++) peaks[s][u].lo = peaks[s][u].hi = NAN;
    peaks_ready = true;
}

static void peaks_get(int s, int u, float* lo, float* hi) {
    peaks_init();
    *lo = peaks[s][u].lo;
    *hi = peaks[s][u].hi;
}

extern "C" void dial_peak_reset(int s, int u) {
    if (s < 0 || s >= NUM_SCREENS || u < 0 || u > 1) return;
    peaks_init();
    peaks[s][u].lo = peaks[s][u].hi = NAN;
}

extern "C" void dial_peak_sample(int s, int u, float v) {
    if (s < 0 || s >= NUM_SCREENS || u < 0 || u > 1 || !isfinite(v)) return;
    peaks_init();
    Peaks& p = peaks[s][u];
    if (isnan(p.lo) || v < p.lo) p.lo = v;
    if (isnan(p.hi) || v > p.hi) p.hi = v;
}

// ── Geometry: everything from the centre and the outer radius ────────────
typedef struct {
    float cx, cy;
    float r;                          // outside of the rim
    float k;                          // size against the one-dial layout (1 = that)
} Geo;

static float r_face(const Geo& g)   { return g.r - 7.0f * g.k; }
static float r_track(const Geo& g)  { return r_face(g) - 9.0f * g.k; }
static float track_w(const Geo& g)  { return 12.0f * g.k; }
static float major_in(const Geo& g) { return r_track(g) - track_w(g) - 10.0f * g.k; }
static float r_tip(const Geo& g)    { return r_track(g) - track_w(g) - 2.0f; }
static const lv_font_t* num_font(const Geo& g) { return g.k >= 0.9f ? &inter_32 : &inter_24; }
static float r_num(const Geo& g)    { return major_in(g) - (g.k >= 0.9f ? 26.0f : 21.0f); }

// ── The screen ───────────────────────────────────────────────────────────
typedef struct {
    Geo g;
    lv_obj_t* obj;                    // the drawn dial
    lv_obj_t* label;                  // field name
    lv_obj_t* peak_val[2];            // [0] highest, [1] lowest
    float shown;                      // where the needle is (smoothed); NAN = never had a reading
    uint32_t last_ms;
    float drawn_angle;                // needle angle as last drawn
    bool needle_drawn;                // the needle is shown (there's been a reading)
    int dp;                           // decimals of the value text, for the peaks
    float peak_lo, peak_hi;           // as last drawn (NAN = none)
    char text[24], unit[16];
    lv_color_t text_col;
} Dial;

typedef struct {
    bool created;
    int count;                        // dials: 1 or 2
    lv_obj_t* root;
    Dial dial[2];
} DialScreen;
static DialScreen* screens = psram_array<DialScreen>(NUM_SCREENS);

// ── Helpers ──────────────────────────────────────────────────────────────
static lv_color_t hex_color(const char* hex, lv_color_t fallback) {
    unsigned int r, g, b;
    if (hex && hex[0] == '#' && sscanf(hex, "#%02x%02x%02x", &r, &g, &b) == 3)
        return lv_color_make((uint8_t)r, (uint8_t)g, (uint8_t)b);
    return fallback;
}

static lv_obj_t* plain_obj(lv_obj_t* parent, int x, int y, int w, int h) {
    lv_obj_t* o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);   // swipes go through
    return o;
}

static lv_obj_t* make_label(lv_obj_t* parent, int x, int y, int w, const lv_font_t* f, lv_color_t c,
                            lv_text_align_t align, const char* txt = "") {
    lv_obj_t* l = lv_label_create(parent);
    lv_label_set_text(l, txt);
    lv_obj_set_pos(l, x, y);
    lv_obj_set_width(l, w);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_obj_set_style_text_align(l, align, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
    return l;
}

static void set_text(lv_obj_t* l, const char* t) {
    if (l && strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}

// Angle (0 = up, clockwise) + radius → point; `side` moves it at right angles (+ = clockwise)
static lv_point_t polar(const Geo& g, float deg, float r, float side = 0.0f) {
    float a = DEG2RAD(deg), sn = sinf(a), cs = cosf(a);
    return {(lv_coord_t)lroundf(g.cx + (r * sn + side * cs) * AX), (lv_coord_t)lroundf(g.cy - r * cs + side * sn)};
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

// Needle angle for a value: even from min to max, or bent through ang_zero
// when 0 is on the scale and an angle is set for it
static float value_angle(const DialConfig& d, float v) {
    const float lo = d.min, hi = d.max;
    if (!(hi > lo) || isnan(v)) return d.ang_min;
    v = clampf(v, lo, hi);
    if (d.ang_zero != DIAL_ANGLE_AUTO && lo < 0.0f && hi > 0.0f) {
        if (v <= 0.0f) return d.ang_min + (d.ang_zero - d.ang_min) * (v - lo) / -lo;
        return d.ang_zero + (d.ang_max - d.ang_zero) * v / hi;
    }
    return d.ang_min + (d.ang_max - d.ang_min) * (v - lo) / (hi - lo);
}

// Smallest of 1, 2, 5 x 10^n that is >= x
static float nice_ceil(float x) {
    if (!(x > 0.0f)) return 1.0f;
    float p = powf(10.0f, floorf(log10f(x)));
    float m = x / p;
    float r = m <= 1.0001f ? 1.0f : m <= 2.0001f ? 2.0f : m <= 5.0001f ? 5.0f : 10.0f;
    return r * p;
}

static float major_step(const DialConfig& d) {
    const float span = d.max - d.min;
    if (!(span > 0.0f)) return 1.0f;
    float st = d.major > 0.0f ? d.major : nice_ceil(span / 7.0f);
    if (span / st > 60.0f) st = nice_ceil(span / 7.0f);      // far too many: automatic instead
    return st;
}

static int scale_decimals(const DialConfig& d, float step) {
    if (d.scale_dp >= 0) return d.scale_dp > 4 ? 4 : d.scale_dp;
    int dp = 0;
    while (dp < 3 && fabsf(step * powf(10.0f, (float)dp) - roundf(step * powf(10.0f, (float)dp))) > 1e-3f) dp++;
    return dp;
}

// The shown sector a value is in (the last one listed wins); -1 = none
static int sector_of(const DialConfig& d, float v) {
    int found = -1;
    for (int k = 0; k < DIAL_SECTORS; k++) {
        if (!(d.sector_on & (1 << k))) continue;
        float a = fminf(d.sector[k].from, d.sector[k].to), b = fmaxf(d.sector[k].from, d.sector[k].to);
        if (v >= a && v <= b) found = k;
    }
    return found;
}

static float hub_radius(const Geo& g, const DialConfig& d) {
    static const float F[3] = {0.30f, 0.38f, 0.46f};
    return r_face(g) * F[d.hub_size < 3 ? d.hub_size : 1];
}

// ── Drawing ──────────────────────────────────────────────────────────────
static void line(lv_draw_ctx_t* dc, lv_point_t a, lv_point_t b, lv_color_t c, lv_coord_t w, bool round = false) {
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = c;
    d.width = w;
    d.round_start = d.round_end = round;
    lv_draw_line(dc, &d, &a, &b);
}

static void text(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y, lv_coord_t x2, const char* txt,
                 const lv_font_t* f, lv_color_t c) {
    if (!txt || !txt[0]) return;
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.font = f;
    d.color = c;
    d.align = LV_TEXT_ALIGN_CENTER;
    d.flag = LV_TEXT_FLAG_EXPAND;
    lv_area_t a = {x1, y, x2, (lv_coord_t)(y + f->line_height)};
    lv_draw_label(dc, &d, &a, txt, NULL);
}

// y to draw text at so its digits are centred on yc
static lv_coord_t digits_y(const lv_font_t* f, float yc) {
    float above = (float)(f->line_height - f->base_line);   // baseline from the top of the line
    float cap = above * 0.72f;                               // height of a digit
    return (lv_coord_t)lroundf(yc - above + cap / 2.0f);
}

// Filled round (on the glass) disc of radius r: row by row, only the rows
// being redrawn
static void fill_disc(lv_draw_ctx_t* dc, const Geo& g, float r, lv_color_t c, lv_opa_t opa) {
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = c;
    d.bg_opa = opa;
    const lv_area_t* clip = dc->clip_area;
    const int cy = (int)lroundf(g.cy), ri = (int)r;
    int y0 = LV_MAX(-ri, clip->y1 - cy), y1 = LV_MIN(ri, clip->y2 - cy);
    for (int y = y0; y <= y1; y++) {
        float hw = sqrtf(fmaxf(0.0f, r * r - (float)y * y)) * AX;
        lv_area_t a = {(lv_coord_t)lroundf(g.cx - hw), (lv_coord_t)(cy + y), (lv_coord_t)lroundf(g.cx + hw), (lv_coord_t)(cy + y)};
        lv_draw_rect(dc, &d, &a);
    }
}

// Smooth edge for a disc (its rows are stepped): a thin ring of short lines
static void disc_edge(lv_draw_ctx_t* dc, const Geo& g, float r, lv_color_t c) {
    for (int k = 0; k < 90; k++)
        line(dc, polar(g, k * 4.0f, r), polar(g, (k + 1) * 4.0f, r), c, 2, true);
}

// Band between radii r_in and r_out from angle a to b, as quads, each
// overlapping the next by half a degree so no seam shows
static void band(lv_draw_ctx_t* dc, const Geo& g, float a, float b, float r_in, float r_out, lv_color_t c) {
    if (a > b) { float t = a; a = b; b = t; }
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = c;
    d.bg_opa = LV_OPA_COVER;
    const bool closed = b - a >= 360.0f;
    const float step = 4.0f;
    for (float x = a; x < b - 0.01f; x += step) {
        float x0 = (x > a || closed) ? x - 0.5f : x;
        float x1 = x + step < b ? x + step : b;
        lv_point_t q[4] = {polar(g, x0, r_out), polar(g, x1, r_out), polar(g, x1, r_in), polar(g, x0, r_in)};
        lv_draw_polygon(dc, &d, q, 4);
    }
}

// The needle's outline at an angle: tapering from the middle to the scale
static void needle_points(const Geo& g, float deg, lv_point_t p[4]) {
    const float w = 9.0f * g.k;
    p[0] = polar(g, deg, -18.0f * g.k, -w);
    p[1] = polar(g, deg, r_tip(g), -1.5f);
    p[2] = polar(g, deg, r_tip(g), 1.5f);
    p[3] = polar(g, deg, -18.0f * g.k, w);
}

static lv_area_t points_area(const lv_point_t* p, int n, int margin) {
    lv_area_t a = {p[0].x, p[0].y, p[0].x, p[0].y};
    for (int i = 1; i < n; i++) {
        a.x1 = LV_MIN(a.x1, p[i].x); a.y1 = LV_MIN(a.y1, p[i].y);
        a.x2 = LV_MAX(a.x2, p[i].x); a.y2 = LV_MAX(a.y2, p[i].y);
    }
    a.x1 -= margin; a.y1 -= margin; a.x2 += margin; a.y2 += margin;
    return a;
}

// Peak marker: a triangle outside the rim, pointing in at the value
static void peak_points(const Geo& g, float deg, lv_point_t p[3]) {
    p[0] = polar(g, deg, g.r + PEAK_GAP);
    p[1] = polar(g, deg, g.r + PEAK_GAP + PEAK_LEN, -8.0f);
    p[2] = polar(g, deg, g.r + PEAK_GAP + PEAK_LEN, 8.0f);
}

static void dial_draw_cb(lv_event_t* e) {
    const int code = (int)(intptr_t)lv_event_get_user_data(e);
    const int s = code >> 1, u = code & 1;
    Dial& n = screens[s].dial[u];
    const Geo& g = n.g;
    const DialConfig& d = *dial_cfg(&screen_configs[s], u);
    lv_draw_ctx_t* dc = lv_event_get_draw_ctx(e);
    const lv_color_t W = lv_color_white();
    const lv_color_t tick_col = hex_color(d.tick_color, W);
    const float a0 = value_angle(d, d.min), a1 = value_angle(d, d.max);
    const float rt = r_track(g), tw = track_w(g);

    // Rim, face, the scale's band and the sectors on it
    band(dc, g, 0.0f, 360.0f, r_face(g) - 1.0f, g.r, hex_color(d.bezel_color, lv_color_make(0x9A, 0xA0, 0xA6)));
    fill_disc(dc, g, r_face(g), hex_color(d.face_color, lv_color_make(0x16, 0x20, 0x2C)),
              (lv_opa_t)(d.face_opa > 100 ? 255 : d.face_opa * 255 / 100));
    band(dc, g, a0, a1, rt - tw, rt, hex_color(d.track_color, lv_color_make(0x3C, 0x43, 0x4B)));
    for (int k = 0; k < DIAL_SECTORS; k++) {
        if (!(d.sector_on & (1 << k))) continue;
        float f = clampf(d.sector[k].from, d.min, d.max), t = clampf(d.sector[k].to, d.min, d.max);
        if (f == t) continue;
        band(dc, g, value_angle(d, f), value_angle(d, t), rt - tw, rt, hex_color(d.sector[k].color, W));
    }

    // Ticks across the band (in the sector's colour where they're in one),
    // numbered at the big ones
    if (d.max > d.min) {
        const float step = major_step(d);
        const int dp = scale_decimals(d, step);
        const int minor = d.minor > 9 ? 9 : d.minor;
        const float mstep = step / (minor + 1);
        const lv_font_t* nf = num_font(g);
        const lv_coord_t mw = g.k >= 0.9f ? 4 : 3;
        long j0 = (long)ceilf(d.min / mstep - 1e-3f), j1 = (long)floorf(d.max / mstep + 1e-3f);
        if (j1 - j0 > 400) j1 = j0 + 400;
        for (long j = j0; j <= j1; j++) {
            const float v = j * mstep;
            const bool major = (j % (minor + 1)) == 0;
            const float ang = value_angle(d, v);
            const int sec = sector_of(d, v);
            const lv_color_t c = sec >= 0 ? hex_color(d.sector[sec].color, tick_col) : tick_col;
            if (major) line(dc, polar(g, ang, major_in(g)), polar(g, ang, rt), c, mw);
            else       line(dc, polar(g, ang, rt - tw), polar(g, ang, rt), c, 2);
            if (major && (d.opts & DIAL_OPT_NUMBERS)) {
                char buf[16];
                float shown = fabsf(v) < mstep / 4 ? 0.0f : v;   // no "-0"
                snprintf(buf, sizeof(buf), "%.*f", dp, shown);
                lv_point_t p = polar(g, ang, r_num(g));
                text(dc, p.x - 50, digits_y(nf, p.y), p.x + 50, buf, nf, tick_col);
            }
        }
    }

    // Peak markers
    if ((d.opts & DIAL_OPT_PEAK_MARKS) && !isnan(n.peak_hi)) {
        lv_draw_rect_dsc_t rd;
        lv_draw_rect_dsc_init(&rd);
        rd.bg_color = tick_col;
        rd.bg_opa = LV_OPA_COVER;
        for (float v : {n.peak_hi, n.peak_lo}) {
            lv_point_t p[3];
            peak_points(g, value_angle(d, v), p);
            lv_draw_polygon(dc, &rd, p, 3);
        }
    }

    // Needle (from under the hub), once there's been a reading
    if (n.needle_drawn) {
        lv_draw_rect_dsc_t rd;
        lv_draw_rect_dsc_init(&rd);
        rd.bg_color = hex_color(d.needle_color, W);
        rd.bg_opa = LV_OPA_COVER;
        lv_point_t p[4];
        needle_points(g, n.drawn_angle, p);
        lv_draw_polygon(dc, &rd, p, 4);
    }

    // Hub, with the value and unit in it
    const float rh = hub_radius(g, d);
    const lv_color_t hub = hex_color(d.hub_color, lv_color_black());
    fill_disc(dc, g, rh, hub, LV_OPA_COVER);
    disc_edge(dc, g, rh, hub);
    if (d.opts & DIAL_OPT_VALUE) {
        // Value size: Medium / Large / X-Large, a size smaller on a small dial,
        // and smaller still if the text doesn't fit
        static const lv_font_t* const FONTS[5] = {&inter_24, &inter_32, &inter_48, &inter_72, &inter_96};
        int fi = (d.value_size < 3 ? d.value_size : 1) + (g.k >= 0.9f ? 2 : 1);
        const lv_coord_t room = (lv_coord_t)(2.0f * rh * AX * 0.9f);
        while (fi > 0 && value_text_width(n.text, FONTS[fi]) > room) fi--;
        const lv_font_t* f = FONTS[fi];
        const lv_font_t* uf = g.k >= 0.9f ? &inter_24 : &inter_16;
        char buf[24];
        value_fit_text(buf, sizeof(buf), n.text, f, room);
        const bool unit = (d.opts & DIAL_OPT_UNIT) && n.unit[0];
        const float cap = (f->line_height - f->base_line) * 0.72f;
        // Value and unit as one block, centred
        const float gap = 8.0f * g.k, uh = unit ? (float)uf->line_height * 0.7f : 0.0f;
        const float block = cap + (unit ? gap + uh : 0.0f);
        const float yc = g.cy - block / 2.0f + cap / 2.0f;
        const lv_coord_t x1 = (lv_coord_t)(g.cx - rh), x2 = (lv_coord_t)(g.cx + rh);
        text(dc, x1, digits_y(f, yc), x2, buf, f, n.text_col);
        if (unit) text(dc, x1, digits_y(uf, yc + cap / 2.0f + gap + uh / 2.0f), x2, n.unit, uf, DIM_COL);
    }
}

// ── Building ─────────────────────────────────────────────────────────────
static void reset_cb(lv_event_t* e) {
    const int code = (int)(intptr_t)lv_event_get_user_data(e);
    dial_peak_reset(code >> 1, code & 1);
    Serial.printf("[DIAL] s=%d dial %d: highest / lowest reset from the screen\n", code >> 1, (code & 1) + 1);
}

// Round Reset button, as the Navigation screen's Set Level button (no text)
static void reset_button(lv_obj_t* parent, int x, int y, int code) {
    lv_obj_t* b = plain_obj(parent, x, y, RESET_D, RESET_D);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(b, 10);             // easier to hit
    lv_obj_set_style_radius(b, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(b, BTN_COL, 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_70, 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_style_border_color(b, lv_color_white(), 0);
    lv_obj_set_style_border_width(b, 2, 0);
    lv_obj_set_style_border_width(b, 4, LV_STATE_PRESSED);
    lv_obj_add_event_cb(b, reset_cb, LV_EVENT_CLICKED, (void*)(intptr_t)code);
}

// One dial: the drawn object (w x h at x, y; the dial centred at cx, cy in
// screen coordinates, outer radius r)
static void build_dial(int s, int u, int x, int y, int w, int h, float cx, float cy, float r) {
    Dial& n = screens[s].dial[u];
    n.g = {cx, cy, r, r / ONE_R};
    n.obj = plain_obj(screens[s].root, x, y, w, h);
    lv_obj_add_event_cb(n.obj, dial_draw_cb, LV_EVENT_DRAW_MAIN, (void*)(intptr_t)(s * 2 + u));
    const DialConfig& d = *dial_cfg(&screen_configs[s], u);
    n.shown = NAN;
    n.peak_lo = n.peak_hi = NAN;
    n.drawn_angle = value_angle(d, d.min);
    strcpy(n.text, "--");
    n.text_col = DIM_COL;
}

extern "C" void dial_display_destroy(int s) {
    if (s < 0 || s >= NUM_SCREENS || !screens[s].created) return;
    if (screens[s].root) lv_obj_del(screens[s].root);
    memset(&screens[s], 0, sizeof(screens[s]));
}

extern "C" void dial_display_create(int s) {
    if (s < 0 || s >= NUM_SCREENS) return;
    dial_display_destroy(s);
    lv_obj_t* scr = ui_screen_obj(s);
    if (!scr) return;
    ScreenConfig* cfg = &screen_configs[s];
    DialScreen& sc = screens[s];
    sc.count = dial_count(cfg->display_type) == 2 ? 2 : 1;
    for (int u = 0; u < sc.count; u++)
        if (dial_cfg(cfg, u)->magic != DIAL_MAGIC) dial_config_defaults(dial_cfg(cfg, u));   // never set up

    sc.root = plain_obj(scr, 0, 0, UI_SCR_W, UI_SCR_H);
    lv_obj_set_style_bg_color(sc.root, hex_color(cfg->dial.bg_color, lv_color_black()), 0);
    lv_obj_set_style_bg_opa(sc.root, LV_OPA_COVER, 0);

    static const char* const NAMES[2] = {"MAX", "MIN"};
    if (sc.count == 1) {
        // One dial in the middle; name top left; highest / lowest on the right
        const DialConfig& d = cfg->dial;
        build_dial(s, 0, UI_SCR_W / 2 - 240, 0, 480, UI_SCR_H, UI_SCR_W / 2, UI_SCR_H / 2, ONE_R);
        Dial& n = sc.dial[0];
        if (d.opts & DIAL_OPT_LABEL) {
            n.label = make_label(sc.root, 12, 12, ONE_SIDE_W, &inter_32, lv_color_make(0xD0, 0xD0, 0xD0), LV_TEXT_ALIGN_LEFT);
            lv_label_set_long_mode(n.label, LV_LABEL_LONG_WRAP);
        }
        if (d.opts & DIAL_OPT_PEAK_TEXT) {
            const int x = UI_SCR_W - 12 - ONE_SIDE_W;
            for (int k = 0; k < 2; k++) {
                make_label(sc.root, x, 120 + k * 84, ONE_SIDE_W, &inter_24, DIM_COL, LV_TEXT_ALIGN_RIGHT, NAMES[k]);
                n.peak_val[k] = make_label(sc.root, x, 146 + k * 84, ONE_SIDE_W, &inter_48,
                                           hex_color(d.value_color, lv_color_white()), LV_TEXT_ALIGN_RIGHT, "--");
            }
            reset_button(sc.root, UI_SCR_W - 12 - RESET_D, 300, s * 2);
        }
    } else {
        // Two dials, one in each half: name centred above it, highest at the
        // top left corner, lowest at the bottom left, Reset at the bottom right
        const int half = UI_SCR_W / 2;
        for (int u = 0; u < 2; u++) {
            const DialConfig& d = *dial_cfg(cfg, u);
            const int x0 = u * half;
            build_dial(s, u, x0, 0, half, UI_SCR_H, x0 + half / 2.0f, TWO_CY, TWO_R);
            Dial& n = sc.dial[u];
            if (d.opts & DIAL_OPT_LABEL)
                n.label = make_label(sc.root, x0 + 10, 6, half - 20, &inter_24, lv_color_make(0xD0, 0xD0, 0xD0),
                                     LV_TEXT_ALIGN_CENTER);
            if (d.opts & DIAL_OPT_PEAK_TEXT) {
                const lv_color_t vc = hex_color(d.value_color, lv_color_white());
                for (int k = 0; k < 2; k++) {
                    const int y = k == 0 ? 40 : 392;
                    make_label(sc.root, x0 + 8, y, 110, &inter_16, DIM_COL, LV_TEXT_ALIGN_LEFT, NAMES[k]);
                    n.peak_val[k] = make_label(sc.root, x0 + 8, y + 18, 110, &inter_32, vc, LV_TEXT_ALIGN_LEFT, "--");
                }
                reset_button(sc.root, x0 + half - 8 - RESET_D, UI_SCR_H - 8 - RESET_D, s * 2 + u);
            }
        }
    }
    sc.created = true;
    Serial.printf("[DIAL] Created on screen %d (%d dial%s)\n", s, sc.count, sc.count == 2 ? "s" : "");
}

// ── Updates ──────────────────────────────────────────────────────────────
extern "C" void dial_display_update(int s, int u, float value, const char* txt, const char* unit, const char* label) {
    if (s < 0 || s >= NUM_SCREENS || !screens[s].created || u < 0 || u >= screens[s].count) return;
    Dial& n = screens[s].dial[u];
    const Geo& g = n.g;
    const DialConfig& d = *dial_cfg(&screen_configs[s], u);
    const uint32_t now = millis();
    bool hub_changed = false;

    // Needle: towards the reading, smoothed (stays put while there's none)
    if (!isnan(value)) {
        static const float TAU_S[3] = {0.0f, 0.25f, 0.8f};
        const float tau = TAU_S[d.smoothing < 3 ? d.smoothing : 1];
        const float dt = n.last_ms ? (now - n.last_ms) / 1000.0f : 0.0f;
        if (isnan(n.shown) || tau <= 0.0f || dt <= 0.0f || dt > 2.0f) n.shown = value;
        else n.shown += (1.0f - expf(-dt / tau)) * (value - n.shown);
    }
    n.last_ms = now;
    const float ang = value_angle(d, isnan(n.shown) ? d.min : n.shown);
    const bool vis = !isnan(n.shown);
    if (fabsf(ang - n.drawn_angle) >= 0.15f || vis != n.needle_drawn) {
        lv_point_t p[4];
        needle_points(g, n.drawn_angle, p);
        lv_area_t old_a = points_area(p, 4, 3);
        needle_points(g, ang, p);
        lv_area_t new_a = points_area(p, 4, 3);
        n.drawn_angle = ang;
        n.needle_drawn = vis;
        lv_obj_invalidate_area(n.obj, &old_a);
        lv_obj_invalidate_area(n.obj, &new_a);
        hub_changed = true;                       // the needle runs under it
    }

    // Value and unit (coloured by the sector it's in, if chosen)
    char buf[24];
    snprintf(buf, sizeof(buf), "%s", txt && txt[0] ? txt : "--");
    lv_color_t col = isnan(value) ? DIM_COL : hex_color(d.value_color, lv_color_white());
    if (!isnan(value) && (d.opts & DIAL_OPT_SECTOR_COL)) {
        int sec = sector_of(d, value);
        if (sec >= 0) col = hex_color(d.sector[sec].color, col);
    }
    if (strcmp(buf, n.text) || strcmp(unit ? unit : "", n.unit) || col.full != n.text_col.full) {
        snprintf(n.text, sizeof(n.text), "%s", buf);
        snprintf(n.unit, sizeof(n.unit), "%s", unit ? unit : "");
        n.text_col = col;
        hub_changed = true;
    }
    if (hub_changed) {
        const float rh = hub_radius(g, d) + 2.0f;
        lv_area_t a = {(lv_coord_t)(g.cx - rh), (lv_coord_t)(g.cy - rh), (lv_coord_t)(g.cx + rh), (lv_coord_t)(g.cy + rh)};
        lv_obj_invalidate_area(n.obj, &a);
    }

    // Field name
    if (n.label) set_text(n.label, label ? label : "");

    // Highest / lowest: markers (redrawn where they were and are) and text
    float lo, hi;
    peaks_get(s, u, &lo, &hi);
    const bool moved = isnan(lo) != isnan(n.peak_lo) ||
        (!isnan(lo) && (fabsf(value_angle(d, lo) - value_angle(d, n.peak_lo)) >= 0.15f ||
                        fabsf(value_angle(d, hi) - value_angle(d, n.peak_hi)) >= 0.15f));
    if (moved && (d.opts & DIAL_OPT_PEAK_MARKS)) {
        for (float v : {n.peak_lo, n.peak_hi, lo, hi}) {
            if (isnan(v)) continue;
            lv_point_t p[3];
            peak_points(g, value_angle(d, v), p);
            lv_area_t a = points_area(p, 3, 3);
            lv_obj_invalidate_area(n.obj, &a);
        }
    }
    n.peak_lo = lo;
    n.peak_hi = hi;
    if (n.peak_val[0]) {
        // Same decimals as the value: counted in its text while it has one
        if (!isnan(value)) {
            int dp = 0;
            const char* dot = strchr(n.text, '.');
            if (dot) while (dot[1 + dp] >= '0' && dot[1 + dp] <= '9') dp++;
            n.dp = dp;
        }
        for (int k = 0; k < 2; k++) {
            float v = k == 0 ? hi : lo;
            if (isnan(v)) snprintf(buf, sizeof(buf), "--");
            else snprintf(buf, sizeof(buf), "%.*f", n.dp, v);
            set_text(n.peak_val[k], buf);
        }
    }
}
