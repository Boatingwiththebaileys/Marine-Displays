// stw_cal_screen.cpp — the water speed calibration on the display (see the header)

#include "stw_cal_screen.h"
#include "stw_calibration.h"
#include "unit_convert.h"
#include "ui.h"
#include <Arduino.h>
#include <math.h>

static const lv_color_t BG     = LV_COLOR_MAKE(0x0B, 0x1A, 0x2A);
static const lv_color_t PANEL  = LV_COLOR_MAKE(0x12, 0x27, 0x3D);
static const lv_color_t GRID   = LV_COLOR_MAKE(0x2E, 0x45, 0x5E);
static const lv_color_t BLUE   = LV_COLOR_MAKE(0x1E, 0x7C, 0xF0);
static const lv_color_t GREEN  = LV_COLOR_MAKE(0x43, 0xA0, 0x47);
static const lv_color_t ORANGE = LV_COLOR_MAKE(0xFF, 0x8F, 0x3A);
static const lv_color_t AMBER  = LV_COLOR_MAKE(0xFF, 0xB0, 0x00);
static const lv_color_t DIM    = LV_COLOR_MAKE(0xB0, 0xB0, 0xB0);
static const lv_color_t GREY   = LV_COLOR_MAKE(0x55, 0x55, 0x55);
static const lv_color_t BROWN  = LV_COLOR_MAKE(0x8D, 0x6E, 0x00);

// Graph, and the plot inside it
static const lv_coord_t GX = 20, GY = 50, GW = 430, GH = 350;
static const lv_coord_t PL = 40, PR = 14, PT = 14, PB = 30;
static const lv_coord_t COL_X = 470, COL_W = 310;            // right-hand column

static bool g_open = false;                            // the table's editor is open
static lv_obj_t* g_root = nullptr;
static lv_obj_t *g_title, *g_graph, *g_live, *g_big, *g_big_lbl, *g_left_btn, *g_right_btn;
static lv_obj_t *g_edit, *g_point, *g_val[2], *g_switch, *g_msg;           // editor
static lv_obj_t *g_run, *g_text, *g_hint, *g_bar, *g_prog;                 // automatic calibration

// The table being edited, in the speed unit shown on the displays
struct EditPoint { float v[2]; };                      // 0 sensor, 1 actual
static EditPoint g_pt[STW_CAL_MAX_POINTS];
static int  g_n = 0, g_sel = -1;
static bool g_on = true, g_dirty = false, g_dragging = false;
static uint32_t g_rev = 0;                             // the saved table this came from
static float g_unit = 1;                               // display units in 1 m/s
static float g_axis = 6;                               // both axes go from 0 to this

static StwRunView g_view;                              // as last drawn
static StwLive    g_now = {NAN, NAN, NAN, NAN};
static StwCurve   g_saved;

static bool running() { return g_view.state != STW_RUN_IDLE; }

// ── The table ────────────────────────────────────────────────────────────
static StwCurve edited() {
    StwCurve c = {};
    c.n = (uint8_t)g_n;
    c.on = g_on;
    for (int i = 0; i < g_n; i++) c.p[i] = {g_pt[i].v[0] / g_unit, g_pt[i].v[1] / g_unit};
    return c;
}

static void load_saved() {
    g_saved = stw_cal_saved();
    g_rev = stw_cal_revision();
    g_unit = convert_speed(1.0f);
    g_n = g_saved.n;
    g_on = g_saved.n ? g_saved.on : true;
    for (int i = 0; i < g_n; i++) g_pt[i] = {{g_saved.p[i].raw * g_unit, g_saved.p[i].real * g_unit}};
    g_sel = g_n ? 0 : -1;
    g_dirty = false;
}

// Set a point, keeping it 0.1 clear of its neighbours so the curve always goes up
static void move_point(int i, float x, float y) {
    float want[2] = {x, y};
    for (int a = 0; a < 2; a++) {
        const float lo = i > 0 ? g_pt[i - 1].v[a] + 0.1f : 0.2f;
        const float hi = i < g_n - 1 ? g_pt[i + 1].v[a] - 0.1f : 99.0f * STW_KN * g_unit;
        float v = roundf(want[a] * 10) / 10;
        v = fmaxf(lo, fminf(hi, v));
        if (fabsf(v - g_pt[i].v[a]) > 0.001f) g_dirty = true;
        g_pt[i].v[a] = v;
    }
}

// Add a point at sensor speed x; false if there's no room for it
static bool add_point(float x, float y) {
    if (g_n >= STW_CAL_MAX_POINTS) return false;
    x = fmaxf(roundf(x * 10) / 10, 0.2f);
    int at = 0;
    while (at < g_n && g_pt[at].v[0] < x) at++;
    for (int a = 0; a < 2; a++)                        // needs 0.1 on both sides, on both axes
        if (at > 0 && at < g_n && g_pt[at].v[a] - g_pt[at - 1].v[a] < 0.199f) return false;
    if (at < g_n && (g_pt[at].v[0] < 0.299f || g_pt[at].v[1] < 0.299f)) return false;
    for (int i = g_n; i > at; i--) g_pt[i] = g_pt[i - 1];
    g_n++;
    g_pt[at] = {{0, 0}};
    move_point(at, x, y);
    g_sel = at;
    g_dirty = true;
    return true;
}

// ── Graph ────────────────────────────────────────────────────────────────
static float tick_step(float top) { return top <= 8 ? 1 : top <= 20 ? 2 : top <= 50 ? 5 : 10; }

static void update_axis() {
    float top = 0;
    auto see = [&](float ms) { if (isfinite(ms)) top = fmaxf(top, ms * g_unit); };
    if (running()) {
        for (int i = 0; i < g_view.n; i++) {
            see(g_view.out[i].raw); see(hypotf(g_view.out[i].vn, g_view.out[i].ve));
            if (g_view.have[i]) see(hypotf(g_view.back[i].vn, g_view.back[i].ve));
        }
        for (int i = 0; i < g_view.result.n; i++) see(g_view.result.p[i].real);
    } else {
        for (int i = 0; i < g_n; i++) top = fmaxf(top, fmaxf(g_pt[i].v[0], g_pt[i].v[1]));
    }
    see(g_now.raw); see(g_now.sog);
    top = fmaxf(top * 1.1f, 3.0f * g_unit);            // at least about 6 knots
    const float s = tick_step(top);
    top = ceilf(top / s) * s;
    // Don't shrink it for a small change, so it doesn't keep jumping
    if (top > g_axis || top < g_axis * 0.7f) g_axis = top;
}

struct Plot { float x0, y0, kx, ky; };
static Plot plot_of(const lv_area_t& a) {
    return {(float)(a.x1 + PL), (float)(a.y2 - PB), (GW - PL - PR) / g_axis, (GH - PT - PB) / g_axis};
}
static lv_point_t at(const Plot& p, float x, float y) {
    return {(lv_coord_t)lroundf(p.x0 + x * p.kx), (lv_coord_t)lroundf(p.y0 - y * p.ky)};
}

static void line(lv_draw_ctx_t* dc, lv_point_t a, lv_point_t b, lv_color_t c, lv_coord_t w, lv_coord_t dash = 0) {
    lv_draw_line_dsc_t d; lv_draw_line_dsc_init(&d); d.color = c; d.width = w;
    if (dash) { d.dash_width = dash; d.dash_gap = dash; }      // horizontal and vertical lines only
    lv_draw_line(dc, &d, &a, &b);
}
static void dot(lv_draw_ctx_t* dc, lv_point_t p, lv_coord_t r, lv_color_t c, bool hollow = false) {
    lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d); d.radius = LV_RADIUS_CIRCLE;
    if (hollow) { d.bg_opa = LV_OPA_TRANSP; d.border_color = c; d.border_width = 3; d.border_opa = LV_OPA_COVER; }
    else { d.bg_color = c; d.bg_opa = LV_OPA_COVER; }
    lv_area_t a = {(lv_coord_t)(p.x - r), (lv_coord_t)(p.y - r), (lv_coord_t)(p.x + r), (lv_coord_t)(p.y + r)};
    lv_draw_rect(dc, &d, &a);
}
static void text(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y, lv_coord_t x2, const char* t, lv_text_align_t al, lv_color_t c) {
    lv_draw_label_dsc_t d; lv_draw_label_dsc_init(&d); d.font = &inter_16; d.color = c; d.align = al;
    lv_area_t a = {x1, y, x2, (lv_coord_t)(y + inter_16.line_height)};
    lv_draw_label(dc, &d, &a, t, NULL);
}
static void curve(lv_draw_ctx_t* dc, const Plot& p, const StwCurve& c, lv_color_t col, lv_coord_t w) {
    if (c.n == 0) return;
    lv_point_t prev = at(p, 0, 0);
    for (int i = 0; i < c.n; i++) {
        lv_point_t q = at(p, c.p[i].raw * g_unit, c.p[i].real * g_unit);
        line(dc, prev, q, col, w);
        prev = q;
    }
    const StwPoint& z = c.p[c.n - 1];                  // on at the same ratio to the edge
    const float r = z.real / z.raw, x = fminf(g_axis, g_axis / r);
    if (x > z.raw * g_unit) line(dc, prev, at(p, x, x * r), col, w);
}

static void graph_draw_cb(lv_event_t* e) {
    lv_draw_ctx_t* dc = lv_event_get_draw_ctx(e);
    lv_area_t a; lv_obj_get_coords(lv_event_get_target(e), &a);
    const Plot p = plot_of(a);
    char b[16];

    const float s = tick_step(g_axis);
    for (float v = 0; v <= g_axis + 0.01f; v += s) {
        line(dc, at(p, v, 0), at(p, v, g_axis), GRID, 1);
        line(dc, at(p, 0, v), at(p, g_axis, v), GRID, 1);
        snprintf(b, sizeof(b), "%.0f", v);
        lv_point_t x = at(p, v, 0), y = at(p, 0, v);
        text(dc, x.x - 20, x.y + 6, x.x + 20, b, LV_TEXT_ALIGN_CENTER, DIM);
        if (v > 0) text(dc, a.x1, y.y - 9, y.x - 6, b, LV_TEXT_ALIGN_RIGHT, DIM);
    }
    line(dc, at(p, 0, 0), at(p, g_axis, g_axis), GRID, 2);         // no correction
    snprintf(b, sizeof(b), running() && g_view.state != STW_RUN_REVIEW ? "GPS %s" : "Actual %s", speed_unit_label());
    text(dc, a.x1 + PL + 8, a.y1 + PT + 2, a.x1 + PL + 130, b, LV_TEXT_ALIGN_LEFT, DIM);
    snprintf(b, sizeof(b), "Sensor %s", speed_unit_label());
    text(dc, a.x2 - 140, a.y2 - PB - 24, a.x2 - PR - 4, b, LV_TEXT_ALIGN_RIGHT, DIM);

    if (!running()) {
        const StwCurve c = edited();
        curve(dc, p, c, g_on ? GREEN : DIM, 3);
        if (isfinite(g_now.raw)) {
            const float x = g_now.raw * g_unit, y = stw_curve_eval(c, g_now.raw) * g_unit;
            line(dc, at(p, x, 0), at(p, x, g_axis), AMBER, 1, 6);
            dot(dc, at(p, x, y), 5, AMBER);
        }
        for (int i = 0; i < g_n; i++) {
            dot(dc, at(p, g_pt[i].v[0], g_pt[i].v[1]), 8, i == g_sel ? lv_color_white() : GREEN);
            if (i == g_sel) dot(dc, at(p, g_pt[i].v[0], g_pt[i].v[1]), 14, BLUE, true);
        }
        return;
    }

    if (g_view.state == STW_RUN_REVIEW) {
        curve(dc, p, g_saved, DIM, 1);                             // the old one
        curve(dc, p, g_view.result, GREEN, 3);
        for (int i = 0; i < g_view.result.n; i++)
            dot(dc, at(p, g_view.result.p[i].raw * g_unit, g_view.result.p[i].real * g_unit), 8, GREEN);
    }
    for (int i = 0; i < g_view.n; i++) {
        const StwLegPoint &o = g_view.out[i], &k = g_view.back[i];
        if (g_view.state == STW_RUN_BACK && !g_view.have[i])       // still wanted on the way back
            line(dc, at(p, o.raw * g_unit, 0), at(p, o.raw * g_unit, g_axis), ORANGE, 3, 8);
        dot(dc, at(p, o.raw * g_unit, hypotf(o.vn, o.ve) * g_unit), 6, BLUE);
        if (g_view.have[i]) dot(dc, at(p, k.raw * g_unit, hypotf(k.vn, k.ve) * g_unit), 6, ORANGE);
    }
    if ((g_view.state == STW_RUN_OUT || g_view.state == STW_RUN_BACK) && isfinite(g_now.raw) && isfinite(g_now.sog))
        dot(dc, at(p, g_now.raw * g_unit, g_now.sog * g_unit), 9, AMBER, true);
}

// ── Widgets ──────────────────────────────────────────────────────────────
static lv_obj_t* label(lv_obj_t* parent, int x, int y, int w, const lv_font_t* f, lv_color_t c) {
    lv_obj_t* l = lv_label_create(parent);
    lv_label_set_text(l, "");
    lv_obj_set_pos(l, x, y);
    lv_obj_set_width(l, w);
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    return l;
}
static lv_obj_t* button(lv_obj_t* parent, int x, int y, int w, int h, const char* txt, lv_color_t c, lv_event_cb_t cb) {
    lv_obj_t* b = lv_btn_create(parent);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_size(b, w, h);
    lv_obj_set_style_bg_color(b, c, 0);
    if (cb) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t* l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &inter_24, 0);
    lv_obj_center(l);
    return b;
}
static lv_obj_t* group(lv_obj_t* parent) {             // right-hand column, above the buttons
    lv_obj_t* g = lv_obj_create(parent);
    lv_obj_remove_style_all(g);
    lv_obj_set_pos(g, COL_X, GY);
    lv_obj_set_size(g, COL_W, 300);
    lv_obj_clear_flag(g, LV_OBJ_FLAG_SCROLLABLE);
    return g;
}
static void set_text(lv_obj_t* l, const char* t) {
    if (strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}
static void show(lv_obj_t* o, bool on) {
    if (on) lv_obj_clear_flag(o, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

static void show_table() {                             // after any change to the table
    char b[32];
    if (g_sel < 0) snprintf(b, sizeof(b), "No points");
    else snprintf(b, sizeof(b), "Point %d of %d", g_sel + 1, g_n);
    set_text(g_point, b);
    for (int a = 0; a < 2; a++) {
        if (g_sel < 0) snprintf(b, sizeof(b), "--"); else snprintf(b, sizeof(b), "%.1f", g_pt[g_sel].v[a]);
        set_text(g_val[a], b);
    }
    if (g_on) lv_obj_add_state(g_switch, LV_STATE_CHECKED); else lv_obj_clear_state(g_switch, LV_STATE_CHECKED);
    set_text(lv_obj_get_child(g_left_btn, 0), g_dirty ? "Discard" : "Close");
    lv_obj_invalidate(g_graph);
}

// Tap: pick a point, or add one. Drag: move the one picked.
static void graph_touch_cb(lv_event_t* e) {
    if (running()) return;
    const lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) { g_dragging = false; return; }
    lv_point_t t; lv_indev_get_point(lv_indev_get_act(), &t);
    lv_area_t a; lv_obj_get_coords(g_graph, &a);
    const Plot p = plot_of(a);
    static lv_point_t from;
    if (code == LV_EVENT_PRESSED) {
        from = t;
        int best = -1; float bd = 30 * 30;             // a finger's reach, pixels
        for (int i = 0; i < g_n; i++) {
            const lv_point_t q = at(p, g_pt[i].v[0], g_pt[i].v[1]);
            const float d = (float)(q.x - t.x) * (q.x - t.x) + (float)(q.y - t.y) * (q.y - t.y);
            if (d < bd) { bd = d; best = i; }
        }
        set_text(g_msg, "");
        if (best >= 0) { g_sel = best; g_dragging = true; }
        else {
            const float x = (t.x - p.x0) / p.kx, y = (p.y0 - t.y) / p.ky;
            if (x <= 0 || y <= 0) return;
            if (add_point(x, y)) g_dragging = true;
            else set_text(g_msg, g_n >= STW_CAL_MAX_POINTS ? "10 points is the most." : "Too close to another point.");
        }
        show_table();
    } else if (code == LV_EVENT_PRESSING && g_dragging && g_sel >= 0) {
        // A tap that wobbles doesn't move it
        if (from.x >= 0 && abs(t.x - from.x) < 6 && abs(t.y - from.y) < 6) return;
        from.x = -1;
        const float ox = g_pt[g_sel].v[0], oy = g_pt[g_sel].v[1];
        move_point(g_sel, (t.x - p.x0) / p.kx, (p.y0 - t.y) / p.ky);
        if (g_pt[g_sel].v[0] != ox || g_pt[g_sel].v[1] != oy) show_table();
    }
}

static void nudge_cb(lv_event_t* e) {                  // - / + : user data 0-3 = sensor -, +, actual -, +
    const lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_SHORT_CLICKED && code != LV_EVENT_LONG_PRESSED_REPEAT) return;
    if (g_sel < 0) return;
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    const float d = (k & 1) ? 0.1f : -0.1f;
    move_point(g_sel, g_pt[g_sel].v[0] + (k < 2 ? d : 0), g_pt[g_sel].v[1] + (k < 2 ? 0 : d));
    show_table();
}

static void add_cb(lv_event_t*) {                      // at the speed the sensor reads now, else past the last one
    float x = isfinite(g_now.raw) && g_now.raw * g_unit >= 0.5f ? g_now.raw * g_unit : g_n ? g_pt[g_n - 1].v[0] + 1.0f : 5.0f;
    const StwCurve c = edited();
    if (add_point(x, stw_curve_eval(c, x / g_unit) * g_unit)) set_text(g_msg, "Set the actual speed for this sensor speed.");
    else set_text(g_msg, g_n >= STW_CAL_MAX_POINTS ? "10 points is the most." : "There's already a point at this speed.");
    show_table();
}
static void delete_cb(lv_event_t*) {
    if (g_sel < 0) return;
    for (int i = g_sel; i < g_n - 1; i++) g_pt[i] = g_pt[i + 1];
    g_n--;
    if (g_sel >= g_n) g_sel = g_n - 1;
    g_dirty = true;
    set_text(g_msg, "");
    show_table();
}
static void switch_cb(lv_event_t*) {
    g_on = lv_obj_has_state(g_switch, LV_STATE_CHECKED);
    g_dirty = true;
    show_table();
}
// Cancel and Retry throw away a run's readings, so with some recorded they
// need a second press within 3 seconds
static lv_obj_t* g_asking = nullptr;
static uint32_t g_ask_ms = 0;
static bool confirmed(lv_obj_t* btn) {
    if (g_view.n == 0 || g_view.state == STW_RUN_FAILED || (g_asking == btn && millis() - g_ask_ms < 3000)) {
        g_asking = nullptr;
        return true;
    }
    g_asking = btn;
    g_ask_ms = millis();
    return false;
}
static void left_cb(lv_event_t*) {                     // Cancel, or Close / Discard
    if (!running()) g_open = false;
    else if (confirmed(g_left_btn)) stw_run_cancel();
}
static void right_cb(lv_event_t*) {                    // Retry, or Save
    if (running()) { if (confirmed(g_right_btn)) stw_run_retry(); return; }
    const char* why = stw_cal_save_curve(edited());
    if (!why) load_saved();
    show_table();
    set_text(g_msg, why ? why : "Saved.");
}
static void big_cb(lv_event_t*) {                      // Auto calibrate; Turn round / Finish; Save
    if (!running()) stw_run_start();
    else if (g_view.state == STW_RUN_REVIEW) stw_run_save();
    else stw_run_next();
}

static void build() {
    g_dragging = false;
    g_asking = nullptr;
    g_root = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(g_root);
    lv_obj_set_size(g_root, UI_SCR_W, UI_SCR_H);
    lv_obj_set_style_bg_color(g_root, BG, 0);
    lv_obj_set_style_bg_opa(g_root, LV_OPA_COVER, 0);
    lv_obj_add_flag(g_root, LV_OBJ_FLAG_CLICKABLE);            // stops swipes to the screens below
    lv_obj_clear_flag(g_root, LV_OBJ_FLAG_SCROLLABLE);

    g_title = label(g_root, GX, 12, 760, &inter_24, lv_color_white());
    g_graph = lv_obj_create(g_root);
    lv_obj_remove_style_all(g_graph);
    lv_obj_set_pos(g_graph, GX, GY);
    lv_obj_set_size(g_graph, GW, GH);
    lv_obj_set_style_bg_color(g_graph, PANEL, 0);
    lv_obj_set_style_bg_opa(g_graph, LV_OPA_COVER, 0);
    lv_obj_add_flag(g_graph, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(g_graph, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(g_graph, graph_draw_cb, LV_EVENT_DRAW_MAIN_END, NULL);
    for (lv_event_code_t c : {LV_EVENT_PRESSED, LV_EVENT_PRESSING, LV_EVENT_RELEASED, LV_EVENT_PRESS_LOST})
        lv_obj_add_event_cb(g_graph, graph_touch_cb, c, NULL);
    g_live = label(g_root, GX, 418, GW, &inter_24, lv_color_white());

    // Editor
    g_edit = group(g_root);
    g_point = label(g_edit, 0, 0, COL_W, &inter_24, lv_color_white());
    static const char* const ROW[2] = {"Sensor", "Actual"};
    for (int a = 0; a < 2; a++) {
        const int y = 36 + a * 60;
        lv_obj_set_style_text_align(g_val[a] = label(g_edit, 160, y + 12, 80, &inter_24, lv_color_white()), LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(label(g_edit, 0, y + 16, 90, &inter_16, DIM), ROW[a]);
        for (int k = 0; k < 2; k++) {
            lv_obj_t* b = button(g_edit, k ? 244 : 94, y, 62, 50, k ? "+" : "-", BLUE, NULL);
            lv_obj_add_event_cb(b, nudge_cb, LV_EVENT_ALL, (void*)(intptr_t)(a * 2 + k));
        }
    }
    button(g_edit, 0, 160, 150, 48, "Add point", BLUE, add_cb);
    button(g_edit, 160, 160, 150, 48, "Delete", GREY, delete_cb);
    lv_label_set_text(label(g_edit, 0, 225, 220, &inter_16, lv_color_white()), "Use this calibration");
    g_switch = lv_switch_create(g_edit);
    lv_obj_set_pos(g_switch, 240, 218);
    lv_obj_set_size(g_switch, 66, 34);
    lv_obj_add_event_cb(g_switch, switch_cb, LV_EVENT_VALUE_CHANGED, NULL);
    g_msg = label(g_edit, 0, 258, COL_W, &inter_16, AMBER);

    // Automatic calibration
    g_run = group(g_root);
    g_text = label(g_run, 0, 0, COL_W, &inter_16, lv_color_white());
    g_hint = label(g_run, 0, 150, COL_W, &inter_24, AMBER);
    g_bar = lv_bar_create(g_run);
    lv_obj_set_pos(g_bar, 0, 250);
    lv_obj_set_size(g_bar, COL_W, 18);
    lv_bar_set_range(g_bar, 0, 100);
    lv_obj_set_style_bg_color(g_bar, GRID, LV_PART_MAIN);
    lv_obj_set_style_bg_color(g_bar, GREEN, LV_PART_INDICATOR);
    g_prog = label(g_run, 0, 274, COL_W, &inter_16, DIM);

    g_big = button(g_root, COL_X, 354, COL_W, 52, "", BLUE, big_cb);
    g_big_lbl = lv_obj_get_child(g_big, 0);
    g_left_btn = button(g_root, COL_X, 414, 150, 52, "", GREY, left_cb);
    g_right_btn = button(g_root, COL_X + 160, 414, 150, 52, "", GREEN, right_cb);
}

void stw_cal_screen_open() { g_open = true; }

void stw_cal_screen_update() {
    static uint32_t last = 0;
    const uint32_t now = millis();
    if (now - last < 250) return;                      // 4 times a second
    last = now;

    StwRunView v;
    stw_run_view(&v);
    if (v.state == STW_RUN_IDLE && !g_open) {
        if (g_root) { lv_obj_del(g_root); g_root = nullptr; }
        return;
    }
    const bool first = !g_root;
    if (first) { build(); g_axis = 0; }
    const bool changed = first || v.state != g_view.state || v.n != g_view.n || v.matched != g_view.matched;
    const bool mode = first || (v.state == STW_RUN_IDLE) != !running();
    g_view = v;
    // Saved here, by the automatic calibration or on the web page; or other units
    if (first || g_rev != stw_cal_revision() || fabsf(g_unit - convert_speed(1.0f)) > 0.001f) {
        load_saved();
        set_text(g_msg, "");
        show_table();
    }

    const StwLive was = g_now;
    g_now = stw_cal_live();
    if (!g_dragging) {
        const float ax = g_axis;
        update_axis();
        // At most the live marker moves: redraw only when it has, by enough to see
        const float px = 1.5f * g_axis / GW / g_unit;
        if (changed || ax != g_axis || isnan(was.raw) != isnan(g_now.raw) || isnan(was.sog) != isnan(g_now.sog) ||
            fabsf(was.raw - g_now.raw) > px || fabsf(was.sog - g_now.sog) > px) lv_obj_invalidate(g_graph);
        else g_now.raw = was.raw, g_now.sog = was.sog;
    }

    char b[96], r[12], s[12];
    const char* u = speed_unit_label();
    auto num = [](char* o, size_t n, float ms) {
        if (isnan(ms)) snprintf(o, n, "--"); else snprintf(o, n, "%.1f", convert_speed(ms));
    };
    num(r, sizeof(r), g_now.raw);
    num(s, sizeof(s), g_now.sog);
    if (running()) {
        if (isnan(g_now.hdg)) snprintf(b, sizeof(b), "Sensor %s   GPS %s %s", r, s, u);
        else snprintf(b, sizeof(b), "Sensor %s  GPS %s %s  Hdg %03d\xC2\xB0", r, s, u, (int)lroundf(g_now.hdg) % 360);
    } else {
        char c[12];
        num(c, sizeof(c), isnan(g_now.raw) ? NAN : g_on ? stw_curve_eval(edited(), g_now.raw) : g_now.raw);
        snprintf(b, sizeof(b), "Sensor %s  Shown %s  GPS %s %s", r, c, s, u);
    }
    set_text(g_live, b);

    if (mode) {
        show(g_edit, !running());
        show(g_run, running());
        g_asking = nullptr;
        set_text(lv_obj_get_child(g_right_btn, 0), running() ? "Retry" : "Save");
        lv_obj_set_style_bg_color(g_right_btn, running() ? BROWN : GREEN, 0);
        set_text(lv_obj_get_child(g_left_btn, 0), running() ? "Cancel" : g_dirty ? "Discard" : "Close");
    }
    if (!running()) {
        set_text(g_title, "Water speed calibration (NMEA 0183)");
        set_text(g_big_lbl, "Auto calibrate");
        lv_obj_set_style_bg_color(g_big, BLUE, 0);
        show(g_big, true);
        return;
    }
    if (g_asking && now - g_ask_ms >= 3000) g_asking = nullptr;
    set_text(lv_obj_get_child(g_left_btn, 0), g_asking == g_left_btn ? "Really?" : "Cancel");
    set_text(lv_obj_get_child(g_right_btn, 0), g_asking == g_right_btn ? "Really?" : "Retry");
    set_text(g_title, v.title);
    set_text(g_text, v.text);
    set_text(g_hint, v.hint);
    const bool leg = v.state == STW_RUN_OUT || v.state == STW_RUN_BACK;
    show(g_bar, leg);
    lv_bar_set_value(g_bar, v.hold_pct, LV_ANIM_OFF);
    if (v.state == STW_RUN_OUT) snprintf(b, sizeof(b), "Steady: %d%%      %d recorded", v.hold_pct, v.n);
    else if (v.state == STW_RUN_BACK) snprintf(b, sizeof(b), "Steady: %d%%      %d of %d recorded", v.hold_pct, v.matched, v.n);
    else if (v.state == STW_RUN_REVIEW) snprintf(b, sizeof(b), "Fit: %s", v.quality);
    else b[0] = '\0';
    set_text(g_prog, b);
    show(g_big, v.can_next || v.state == STW_RUN_REVIEW);
    set_text(g_big_lbl, v.state == STW_RUN_REVIEW ? "Save" : v.state == STW_RUN_OUT ? "Turn round" : "Finish with these");
    lv_obj_set_style_bg_color(g_big, v.state == STW_RUN_REVIEW ? GREEN : BLUE, 0);
}
