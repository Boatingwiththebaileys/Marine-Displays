// graph_display.cpp — the Graph screen (see graph_display.h)
//
// Drawn by hand in one full-screen object, like the Navigation screen's
// tapes. Layout, top to bottom:
//   series 1: colour key, label (white), value and unit (in its colour)
//   the chart: series 1's value axis on the left, series 2's on the right
//     (each its own scale, in the series' colour, a label at every grid
//     line); the time axis below, shared ("now" at the right, "30s ago"...)
//   series 2: as series 1, if set
// A series set to None has no row, and the chart takes the space.

#include "graph_display.h"
#include "ui.h"
#include "screen_config_c_api.h"
#include "value_label.h"   // value_text_width
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <math.h>

// ── Time ranges (GraphTimeRange) ─────────────────────────────────────────
static const uint32_t RANGE_MS[6]    = {10000, 30000, 60000, 300000, 600000, 1800000};
static const uint32_t SAMPLE_MS[6]   = {100, 100, 200, 1000, 2000, 6000};    // 100-300 points
static const uint32_t TIME_TICK_MS[6] = {2000, 5000, 10000, 60000, 120000, 300000};

static int time_range(int s) {
    uint8_t tr = screen_configs[s].graph_time_range;
    return tr > 5 ? 0 : tr;
}

// ── Readings, in PSRAM ───────────────────────────────────────────────────
#define MAX_GRAPH_POINTS 300

typedef struct {
    char label[48];
    char text[24];
    char unit[16];
} SeriesHeader;

typedef struct {
    float    v[2][MAX_GRAPH_POINTS];    // NAN = no data (a gap in the line)
    uint32_t t[MAX_GRAPH_POINTS];       // millis() of each reading
    uint16_t head;                      // the newest
    uint16_t count;
    uint32_t last_ms;                   // when the last reading was kept
    uint32_t sig;                       // the fields they're from
    SeriesHeader hdr[2];                // what the rows above / below show
} GraphData;

static GraphData* g_data[NUM_SCREENS] = {NULL};
static lv_obj_t* g_obj[NUM_SCREENS] = {NULL};
static lv_obj_t* g_bg[NUM_SCREENS] = {NULL};

// A series is shown if its path is set ("" or "0" = None)
static bool series_on(const char* path) {
    return path && path[0] != '\0' && strcmp(path, "0") != 0;
}

static const char* series_path(int s, int k) {
    return k == 0 ? screen_configs[s].number_path : screen_configs[s].graph_path_2;
}

// Changes when either field does (FNV-1a of both paths)
static uint32_t fields_sig(int s) {
    uint32_t h = 2166136261u;
    for (int k = 0; k < 2; k++) {
        const char* p = series_on(series_path(s, k)) ? series_path(s, k) : "";
        for (; *p; p++) { h ^= (uint8_t)*p; h *= 16777619u; }
        h ^= 0xFF; h *= 16777619u;
    }
    return h;
}

void graph_data_ensure_buffer(int s) {
    if (s < 0 || s >= NUM_SCREENS || g_data[s]) return;
    GraphData* d = (GraphData*)heap_caps_calloc(1, sizeof(GraphData), MALLOC_CAP_SPIRAM);
    if (!d) { Serial.printf("[GRAPH] PSRAM alloc failed for screen %d\n", s); return; }
    d->sig = fields_sig(s);
    g_data[s] = d;
}

void graph_data_free(int s) {
    if (s < 0 || s >= NUM_SCREENS || !g_data[s]) return;
    heap_caps_free(g_data[s]);
    g_data[s] = NULL;
}

// ── Colours, fonts and layout ────────────────────────────────────────────
static const lv_color_t WHITE    = LV_COLOR_MAKE(0xFF, 0xFF, 0xFF);
static const lv_color_t AXIS_TXT = LV_COLOR_MAKE(0xA8, 0xA8, 0xA8);   // axis labels, units
static const lv_color_t GRID     = LV_COLOR_MAKE(0x34, 0x34, 0x34);
static const lv_color_t ZERO     = LV_COLOR_MAKE(0x70, 0x70, 0x70);   // grid line at 0
static const lv_color_t FRAME    = LV_COLOR_MAKE(0x60, 0x60, 0x60);   // the axis lines

#define F_AXIS  (&inter_16)
#define F_LABEL (&inter_24)
#define F_VALUE (&inter_32)
static const lv_coord_t ROW_H = 46;     // a series row
static const lv_coord_t MARGIN = 14;

static lv_color_t hex_color(const char* hex, lv_color_t fallback) {
    if (!hex || hex[0] != '#' || strlen(hex) != 7) return fallback;
    unsigned long v = strtoul(hex + 1, NULL, 16);
    return lv_color_make((v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF);
}

// Series colours. Series 1's is number_font_color; black (unset) would be
// invisible, so it's green then.
static lv_color_t series_color(int s, int k) {
    if (k == 1) return hex_color(screen_configs[s].graph_color_2, lv_color_make(0xFF, 0x00, 0x00));
    lv_color_t c = hex_color(screen_configs[s].number_font_color, lv_color_make(0x00, 0xFF, 0x00));
    if (c.ch.red <= 1 && c.ch.green <= 2 && c.ch.blue <= 1) c = lv_color_make(0x00, 0xFF, 0x00);
    return c;
}

// Where the rows and the chart go
struct Layout {
    bool on[2];
    lv_coord_t row_y[2];        // top of each series row
    lv_coord_t top, bottom;     // the chart's plot area (y)
};
static Layout layout(int s) {
    Layout L;
    L.on[0] = series_on(series_path(s, 0));
    L.on[1] = series_on(series_path(s, 1));
    L.row_y[0] = 6;
    L.row_y[1] = UI_SCR_H - ROW_H - 2;
    L.top = L.on[0] ? L.row_y[0] + ROW_H + 8 : 16;
    lv_coord_t below = L.on[1] ? L.row_y[1] - 4 : UI_SCR_H - 8;
    L.bottom = below - F_AXIS->line_height - 4;         // room for the time labels
    return L;
}

// ── Drawing helpers ──────────────────────────────────────────────────────
static void fill(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y1, lv_coord_t x2, lv_coord_t y2,
                 lv_color_t c, lv_opa_t opa = LV_OPA_COVER) {
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = c;
    d.bg_opa = opa;
    lv_area_t a = {x1, y1, x2, y2};
    lv_draw_rect(dc, &d, &a);
}

static void line(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y1, lv_coord_t x2, lv_coord_t y2,
                 lv_color_t c, lv_coord_t w, bool round = false) {
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = c;
    d.width = w;
    d.round_start = d.round_end = round ? 1 : 0;
    lv_point_t a = {x1, y1}, b = {x2, y2};
    lv_draw_line(dc, &d, &a, &b);
}

// Text in the box x1..x2 from y (one line)
static void text(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y, lv_coord_t x2, const char* txt,
                 const lv_font_t* f, lv_color_t c, lv_text_align_t align) {
    if (!txt || !txt[0] || x2 <= x1) return;
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.font = f;
    d.color = c;
    d.align = align;
    d.flag = LV_TEXT_FLAG_EXPAND;
    lv_area_t a = {x1, y, x2, (lv_coord_t)(y + f->line_height)};
    lv_draw_label(dc, &d, &a, txt, NULL);
}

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

// Top of text in font f so its baseline is on `base`
static lv_coord_t top_for_baseline(const lv_font_t* f, lv_coord_t base) {
    return base - (f->line_height - f->base_line);
}

// ── Series rows ──────────────────────────────────────────────────────────
// [key] Label .................................. 12.3 kn
static void draw_row(lv_draw_ctx_t* dc, int s, int k, lv_coord_t y) {
    const SeriesHeader& h = g_data[s]->hdr[k];
    const lv_color_t col = series_color(s, k);
    const lv_coord_t base = y + F_VALUE->line_height - F_VALUE->base_line;   // shared baseline
    const lv_coord_t x1 = MARGIN, x2 = UI_SCR_W - MARGIN;

    // Value and unit, right-aligned
    const char* val = h.text[0] ? h.text : "--";
    lv_coord_t uw = h.unit[0] ? text_w(h.unit, F_LABEL) : 0;
    lv_coord_t vw = text_w(val, F_VALUE);
    lv_coord_t vx2 = x2 - (uw ? uw + 6 : 0);
    if (uw) text(dc, x2 - uw, top_for_baseline(F_LABEL, base), x2, h.unit, F_LABEL, AXIS_TXT, LV_TEXT_ALIGN_RIGHT);
    text(dc, vx2 - vw, top_for_baseline(F_VALUE, base), vx2, val, F_VALUE, col, LV_TEXT_ALIGN_RIGHT);

    // Colour key: a short thick line in the series' colour
    const lv_coord_t ky = base - 8;
    line(dc, x1, ky, x1 + 22, ky, col, 4, true);

    // Label in white, in what's left
    const lv_coord_t lx = x1 + 32, lx2 = vx2 - vw - 16;
    char lbl[64];
    fit_ellipsis(lbl, sizeof(lbl), h.label, F_LABEL, lx2 - lx);
    text(dc, lx, top_for_baseline(F_LABEL, base), lx2, lbl, F_LABEL, WHITE, LV_TEXT_ALIGN_LEFT);
}

// ── Value axis ───────────────────────────────────────────────────────────
// Each series has its own value axis: series 1 on the left, series 2 on the
// right, each labelled in the series' colour with its Decimals setting
// (automatic: from the grid step). The two have the same number of steps, so
// they share the grid lines.
struct Scale {
    bool  have;         // any data in the time range
    float lo, hi;       // the axis: lo at the bottom, hi at the top (grid lines)
    float step;         // between grid lines
    int   n;            // number of steps
    int   dp;           // decimals of the labels
};

// A tidy step (1, 2 or 5 x 10^n) giving about five steps over lo..hi, the
// axis rounded out to whole steps. With a Decimals setting, no step finer
// than it can show (0 decimals: whole numbers).
static Scale make_scale(float lo, float hi, bool have, int dp_set) {
    Scale sc;
    sc.have = have;
    if (!have) { lo = 0; hi = 1; }
    const float min_step = dp_set >= 0 ? powf(10.0f, (float)-dp_set) : 0.0f;
    float span = hi - lo;
    float pad = span > 1e-6f * fmaxf(1.0f, fabsf(hi)) ? span * 0.05f
                                                       : fmaxf(fmaxf(fabsf(hi) * 0.05f, min_step), 0.5f);
    float a = lo - pad, b = hi + pad;
    if (lo >= 0.0f && a < 0.0f) a = 0.0f;       // never below 0 for values that aren't
    float raw = (b - a) / 5.0f;
    float mag = powf(10.0f, floorf(log10f(raw)));
    float f = raw / mag;
    float step = (f <= 1.0f ? 1.0f : f <= 2.0f ? 2.0f : f <= 5.0f ? 5.0f : 10.0f) * mag;
    if (step < min_step) step = min_step;
    sc.lo = floorf(a / step + 1e-4f) * step;
    int n = (int)ceilf((b - sc.lo) / step - 1e-4f);
    sc.n = n < 1 ? 1 : n;
    sc.hi = sc.lo + sc.n * step;
    sc.step = step;
    if (dp_set >= 0) sc.dp = dp_set;
    else {
        int d = (int)ceilf(-log10f(step) - 1e-4f);
        sc.dp = d < 0 ? 0 : d > 4 ? 4 : d;
    }
    return sc;
}

static void axis_label(char* b, size_t n, float v, const Scale& sc) {
    if (fabsf(v) < sc.step * 1e-3f) v = 0.0f;          // not "-0"
    snprintf(b, n, "%.*f", sc.dp, v);
}

// More steps, to match the other axis: alternately above and below (not
// below 0 if the axis starts there)
static void extend_scale(Scale& sc, int n) {
    for (bool up = true; sc.n < n; up = !up) {
        if (!up && sc.lo >= 0.0f && sc.lo - sc.step < -1e-6f) up = true;
        if (up) sc.hi += sc.step; else sc.lo -= sc.step;
        sc.n++;
    }
}

// The widest label on an axis
static lv_coord_t axis_width(const Scale& sc) {
    char b[16];
    lv_coord_t w = 0;
    for (int j = 0; sc.have && j <= sc.n; j++) {
        axis_label(b, sizeof(b), sc.lo + j * sc.step, sc);
        w = LV_MAX(w, text_w(b, F_AXIS));
    }
    return w;
}

// ── The chart ────────────────────────────────────────────────────────────
static void draw_cb(lv_event_t* e) {
    const int s = (int)(intptr_t)lv_event_get_user_data(e);
    lv_draw_ctx_t* dc = lv_event_get_draw_ctx(e);
    GraphData* d = g_data[s];
    if (!d) return;
    const Layout L = layout(s);
    const int tr = time_range(s);
    const uint32_t range = RANGE_MS[tr];
    const uint32_t gap_ms = SAMPLE_MS[tr] * 3 + 500;   // longer between readings: a break in the line
    const uint8_t type = screen_configs[s].graph_chart_type;   // 0 line, 1 bar, 2 scatter

    // The readings in the time range, newest first: i = 0 .. n_in-1
    const uint32_t t_new = d->count ? d->t[d->head] : 0;
    int n_in = 0;
    float lo[2] = {INFINITY, INFINITY}, hi[2] = {-INFINITY, -INFINITY};
    for (int i = 0; i < d->count; i++) {
        int idx = (d->head + MAX_GRAPH_POINTS - i) % MAX_GRAPH_POINTS;
        if (t_new - d->t[idx] > range) break;
        n_in++;
        for (int k = 0; k < 2; k++) {
            float v = d->v[k][idx];
            if (!L.on[k] || !isfinite(v)) continue;
            if (v < lo[k]) lo[k] = v;
            if (v > hi[k]) hi[k] = v;
        }
    }
    // A scale for each series shown, with the same number of steps
    Scale sc[2];
    int steps = 1;
    for (int k = 0; k < 2; k++) {
        sc[k] = make_scale(lo[k], hi[k], L.on[k] && lo[k] <= hi[k],
                           screen_value_decimals(&screen_configs[s], k));
        if (sc[k].have) steps = LV_MAX(steps, sc[k].n);
    }
    for (int k = 0; k < 2; k++) {
        if (sc[k].have) extend_scale(sc[k], steps);
        else { sc[k].lo = 0; sc[k].hi = 1; sc[k].n = steps; sc[k].step = 1.0f / steps; }
    }
    const bool any = sc[0].have || sc[1].have;

    // Left axis: series 1; right axis: series 2. Their labels' widths set
    // where the chart starts and ends.
    const lv_coord_t lw = L.on[0] ? axis_width(sc[0]) : 0;
    const lv_coord_t rw = L.on[1] ? axis_width(sc[1]) : 0;
    const lv_coord_t x1 = MARGIN + (lw ? lw + 8 : 4);
    const lv_coord_t x2 = UI_SCR_W - MARGIN - (rw ? rw + 8 : 6);
    const lv_coord_t y1 = L.top, y2 = L.bottom;
    auto ypos = [&](int k, float v) {
        return (lv_coord_t)lroundf(y2 - (v - sc[k].lo) * (y2 - y1) / (sc[k].hi - sc[k].lo));
    };
    auto xpos = [&](uint32_t age) { return (lv_coord_t)lroundf(x2 - (float)age * (x2 - x1) / range); };

    // Background, grid lines (shared), each axis' labels at them
    fill(dc, x1, y1, x2, y2, lv_color_black(), LV_OPA_50);
    const lv_coord_t half = F_AXIS->line_height / 2;
    char lbl[16];
    for (int j = 0; j <= steps; j++) {
        lv_coord_t y = (lv_coord_t)lroundf(y2 - (float)j * (y2 - y1) / steps);
        // A brighter line at 0 on the left axis (else the right)
        const int pk = sc[0].have ? 0 : 1;
        bool zero = sc[pk].have && fabsf(sc[pk].lo + j * sc[pk].step) < sc[pk].step * 1e-3f;
        if (j > 0) line(dc, x1, y, x2, y, zero ? ZERO : GRID, 1);
        if (sc[0].have) {
            axis_label(lbl, sizeof(lbl), sc[0].lo + j * sc[0].step, sc[0]);
            text(dc, MARGIN, y - half, x1 - 8, lbl, F_AXIS, series_color(s, 0), LV_TEXT_ALIGN_RIGHT);
        }
        if (sc[1].have) {
            axis_label(lbl, sizeof(lbl), sc[1].lo + j * sc[1].step, sc[1]);
            text(dc, x2 + 8, y - half, UI_SCR_W - MARGIN, lbl, F_AXIS, series_color(s, 1), LV_TEXT_ALIGN_LEFT);
        }
    }
    // Time axis, shared: how long ago, in seconds or minutes as suits the
    // time range
    const uint32_t tick = TIME_TICK_MS[tr];
    const lv_coord_t ty = y2 + 4;
    for (uint32_t age = 0; age <= range; age += tick) {
        lv_coord_t x = xpos(age);
        if (age > 0 && age < range) line(dc, x, y1, x, y2, GRID, 1);
        char t[16];
        if (age == 0)          snprintf(t, sizeof(t), "now");
        else if (tick < 60000) snprintf(t, sizeof(t), "%us ago", (unsigned)(age / 1000));
        else                   snprintf(t, sizeof(t), "%u min ago", (unsigned)(age / 60000));
        lv_coord_t w = text_w(t, F_AXIS);
        // Centred on its line; the end ones inside the chart's edges
        lv_coord_t tx = age == 0 ? x2 - w : age >= range ? x1 : x - w / 2;
        text(dc, tx, ty, tx + w + 2, t, F_AXIS, AXIS_TXT, LV_TEXT_ALIGN_LEFT);
    }
    // The axes
    if (L.on[0] || !L.on[1]) line(dc, x1, y1, x1, y2, FRAME, 1);
    if (L.on[1]) line(dc, x2, y1, x2, y2, FRAME, 1);
    line(dc, x1, y2, x2, y2, FRAME, 1);

    if (!any) {
        const char* msg = d->count ? "No data" : "Waiting for data";
        text(dc, x1, (y1 + y2) / 2 - F_LABEL->line_height / 2, x2, msg, F_LABEL, AXIS_TXT, LV_TEXT_ALIGN_CENTER);
    }

    // The series (series 2 first, so series 1 is on top)
    const bool both = L.on[0] && L.on[1];
    lv_coord_t bw = (lv_coord_t)((float)(x2 - x1) * SAMPLE_MS[tr] / range);
    if (bw < 2) bw = 2;
    for (int k = 1; k >= 0; k--) {
        if (!L.on[k] || !sc[k].have) continue;
        const lv_color_t col = series_color(s, k);
        const lv_coord_t base = (sc[k].lo < 0 && sc[k].hi > 0) ? ypos(k, 0) : y2;   // bars grow from 0
        bool have_prev = false;                 // a point to draw the line on from
        lv_coord_t px = 0, py = 0;
        uint32_t newer_t = t_new;               // the reading just newer than this one
        for (int i = 0; i < n_in; i++) {
            int idx = (d->head + MAX_GRAPH_POINTS - i) % MAX_GRAPH_POINTS;
            float v = d->v[k][idx];
            if (newer_t - d->t[idx] > gap_ms) have_prev = false;   // readings missed: a break
            newer_t = d->t[idx];
            if (!isfinite(v)) { have_prev = false; continue; }
            // Most fields arrive less often than they're sampled (every 0.5-
            // 2.5 s), so the same value is kept several times. Line and
            // scatter: only where it changed (the first of a run; and the
            // newest), so the line goes straight from one reading to the next
            // instead of in steps.
            if (type != 1 && i > 0 && i + 1 < n_in) {
                int oidx = (idx + MAX_GRAPH_POINTS - 1) % MAX_GRAPH_POINTS;
                if (d->v[k][oidx] == v && d->t[idx] - d->t[oidx] <= gap_ms) continue;
            }
            lv_coord_t x = xpos(t_new - d->t[idx]), y = ypos(k, v);
            if (type == 1) {                    // bar: side by side when there are two
                lv_coord_t bx2 = x, bx1 = x - bw + 1;
                if (both) { lv_coord_t mid = bx1 + bw / 2; if (k == 0) bx1 = mid; else bx2 = mid - 1; }
                if (bx1 < x1 + 1) bx1 = x1 + 1;
                if (bx2 >= bx1) fill(dc, bx1, LV_MIN(y, base), bx2, LV_MAX(y, base), col);
            } else if (type == 2) {             // scatter
                fill(dc, x - 2, y - 2, x + 2, y + 2, col);
            } else {                            // line, broken at gaps
                if (have_prev) line(dc, px, py, x, y, col, 3, true);
                else fill(dc, x - 1, y - 1, x + 1, y + 1, col);
            }
            have_prev = true;
            px = x; py = y;
        }
    }

    // The series rows
    for (int k = 0; k < 2; k++)
        if (L.on[k]) draw_row(dc, s, k, L.row_y[k]);
}

// ── Screen objects ───────────────────────────────────────────────────────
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

void graph_display_create(int s) {
    if (s < 0 || s >= NUM_SCREENS) return;
    lv_obj_t* screen = get_screen_obj(s);
    if (!screen) return;
    graph_display_destroy(s);                   // the readings are kept
    graph_data_ensure_buffer(s);

    // Hide the gauge's needles and icons
    lv_obj_t* const needles[] = {ui_Needle, ui_Needle2, ui_Needle3, ui_Needle4, ui_Needle5};
    lv_obj_t* const lower[]   = {ui_Lower_Needle, ui_Lower_Needle2, ui_Lower_Needle3, ui_Lower_Needle4, ui_Lower_Needle5};
    lv_obj_t* const top_ic[]  = {ui_TopIcon1, ui_TopIcon2, ui_TopIcon3, ui_TopIcon4, ui_TopIcon5};
    lv_obj_t* const bot_ic[]  = {ui_BottomIcon1, ui_BottomIcon2, ui_BottomIcon3, ui_BottomIcon4, ui_BottomIcon5};
    for (lv_obj_t* o : {needles[s], lower[s], top_ic[s], bot_ic[s]})
        if (o) lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);

    ScreenConfig& cfg = screen_configs[s];
    if (strcmp(cfg.background_path, "Custom Color") == 0) {
        g_bg[s] = lv_obj_create(screen);
        lv_obj_remove_style_all(g_bg[s]);
        lv_obj_set_size(g_bg[s], LV_PCT(100), LV_PCT(100));
        lv_obj_set_style_bg_color(g_bg[s], hex_color(cfg.number_bg_color, lv_color_black()), 0);
        lv_obj_set_style_bg_opa(g_bg[s], LV_OPA_COVER, 0);
        lv_obj_clear_flag(g_bg[s], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(g_bg[s], LV_OBJ_FLAG_CLICKABLE);
    }

    // One object for the lot. Not clickable: swipes go through to the screen.
    lv_obj_t* o = lv_obj_create(screen);
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, UI_SCR_W, UI_SCR_H);
    lv_obj_set_pos(o, 0, 0);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(o, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_add_event_cb(o, draw_cb, LV_EVENT_DRAW_MAIN, (void*)(intptr_t)s);
    g_obj[s] = o;
}

static bool copy_if_changed(char* dst, size_t n, const char* src) {
    if (!src) src = "";
    if (strncmp(dst, src, n - 1) == 0) return false;
    strncpy(dst, src, n - 1);
    dst[n - 1] = '\0';
    return true;
}

void graph_display_update(int s, const GraphSeries* s1, const GraphSeries* s2) {
    if (s < 0 || s >= NUM_SCREENS) return;
    graph_data_ensure_buffer(s);
    GraphData* d = g_data[s];
    if (!d) return;

    // A field changed: start again
    uint32_t sig = fields_sig(s);
    if (sig != d->sig) {
        d->head = d->count = 0;
        d->last_ms = 0;
        d->sig = sig;
        memset(d->hdr, 0, sizeof(d->hdr));
    }

    // The rows' text
    const GraphSeries* in[2] = {s1, s2};
    bool rows_changed = false;
    for (int k = 0; k < 2; k++) {
        SeriesHeader& h = d->hdr[k];
        rows_changed |= copy_if_changed(h.label, sizeof(h.label), in[k] ? in[k]->label : "");
        rows_changed |= copy_if_changed(h.text, sizeof(h.text), in[k] ? in[k]->text : "");
        rows_changed |= copy_if_changed(h.unit, sizeof(h.unit), in[k] ? in[k]->unit : "");
    }

    // A reading once per sample interval
    const uint32_t now = millis();
    const bool sample = d->count == 0 || now - d->last_ms >= SAMPLE_MS[time_range(s)];
    if (sample) {
        d->last_ms = now;
        d->head = (d->head + 1) % MAX_GRAPH_POINTS;
        d->t[d->head] = now;
        d->v[0][d->head] = s1 ? s1->value : NAN;
        d->v[1][d->head] = s2 ? s2->value : NAN;
        if (d->count < MAX_GRAPH_POINTS) d->count++;
    }

    lv_obj_t* o = g_obj[s];
    if (!o) return;
    if (sample) { lv_obj_invalidate(o); return; }
    if (rows_changed) {                         // just the rows
        const Layout L = layout(s);
        for (int k = 0; k < 2; k++) {
            if (!L.on[k]) continue;
            lv_area_t a = {0, L.row_y[k], UI_SCR_W - 1, (lv_coord_t)(L.row_y[k] + ROW_H - 1)};
            lv_obj_invalidate_area(o, &a);
        }
    }
}

void graph_display_destroy(int s) {
    if (s < 0 || s >= NUM_SCREENS) return;
    if (g_obj[s]) { lv_obj_del(g_obj[s]); g_obj[s] = NULL; }
    if (g_bg[s])  { lv_obj_del(g_bg[s]);  g_bg[s] = NULL; }
    // The readings (PSRAM) are kept, so the graph is full when shown again
}
