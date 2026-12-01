// imu_cal_screen.cpp — the IMU calibration steps on the display (see the header)

#include "imu_cal_screen.h"
#include "imu_calibration.h"
#include "ui.h"
#include <Arduino.h>
#include <math.h>

static const lv_color_t BG      = LV_COLOR_MAKE(0x0B, 0x1A, 0x2A);
static const lv_color_t BLUE    = LV_COLOR_MAKE(0x1E, 0x7C, 0xF0);
static const lv_color_t GREEN   = LV_COLOR_MAKE(0x43, 0xA0, 0x47);
static const lv_color_t PALE    = LV_COLOR_MAKE(0x2E, 0x45, 0x5E);
static const lv_color_t AMBER   = LV_COLOR_MAKE(0xFF, 0xB0, 0x00);
static const lv_color_t RED     = LV_COLOR_MAKE(0xE5, 0x39, 0x35);
static const lv_color_t DIM     = LV_COLOR_MAKE(0xB0, 0xB0, 0xB0);
static const lv_color_t DKGREEN = LV_COLOR_MAKE(0x2E, 0x6B, 0x32);   // a heading with a few readings

static lv_obj_t* g_root = nullptr;
static lv_obj_t *g_title, *g_steps[2], *g_pic, *g_text, *g_hint, *g_bar, *g_prog;
static lv_obj_t *g_btn_cancel, *g_btn_retry, *g_btn_save;
static ImuCalView g_view;          // as last drawn

// ── Drawing helpers ──────────────────────────────────────────────────────
static void line(lv_draw_ctx_t* dc, lv_point_t a, lv_point_t b, lv_color_t c, lv_coord_t w) {
    lv_draw_line_dsc_t d; lv_draw_line_dsc_init(&d); d.color = c; d.width = w;
    lv_draw_line(dc, &d, &a, &b);
}
static void poly(lv_draw_ctx_t* dc, const lv_point_t* p, uint16_t n, lv_color_t c) {
    lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d); d.bg_color = c; d.bg_opa = LV_OPA_COVER;
    lv_draw_polygon(dc, &d, p, n);
}
static void dot(lv_draw_ctx_t* dc, lv_coord_t x, lv_coord_t y, lv_color_t c) {
    lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d); d.bg_color = c; d.bg_opa = LV_OPA_COVER;
    lv_area_t a = {(lv_coord_t)(x - 1), (lv_coord_t)(y - 1), (lv_coord_t)(x + 1), (lv_coord_t)(y + 1)};
    lv_draw_rect(dc, &d, &a);
}
static void text(lv_draw_ctx_t* dc, lv_coord_t x1, lv_coord_t y, lv_coord_t x2, const char* t,
                 const lv_font_t* f, lv_color_t c) {
    lv_draw_label_dsc_t d; lv_draw_label_dsc_init(&d); d.font = f; d.color = c; d.align = LV_TEXT_ALIGN_CENTER;
    lv_area_t a = {x1, y, x2, (lv_coord_t)(y + f->line_height)};
    lv_draw_label(dc, &d, &a, t, NULL);
}
// Screen x is scaled (UI_PX_ASPECT_X) so circles are round on the glass
static lv_point_t polar(float cx, float cy, float r, float deg) {
    float a = (deg - 90.0f) * 0.017453293f;
    return {(lv_coord_t)lroundf(cx + r * cosf(a) * UI_PX_ASPECT_X), (lv_coord_t)lroundf(cy + r * sinf(a))};
}

// Readings (forward, starboard) as a dot cloud in a circle of radius rad
// around (cx, cy); cal: through the fitted correction
static void draw_points(lv_draw_ctx_t* dc, float cx, float cy, float rad, bool cal, lv_color_t col) {
    int n = imu_cal_sample_count();
    if (n == 0) return;
    float c[2] = {0, 0}, W[2][2] = {{1, 0}, {0, 1}}, R = 0;
    bool fit = imu_cal_fit(c, W, &R);
    if (cal && !fit) return;
    float m = 1.0f;
    for (int i = 0; i < n; i++) {
        float x, y; imu_cal_sample(i, &x, &y);
        if (cal) { float u = x - c[0], v = y - c[1]; x = W[0][0] * u + W[0][1] * v; y = W[1][0] * u + W[1][1] * v; }
        m = fmaxf(m, fmaxf(fabsf(x), fabsf(y)));
    }
    float k = rad / m;
    int step = n > 400 ? n / 400 : 1;
    for (int i = 0; i < n; i += step) {
        float x, y; imu_cal_sample(i, &x, &y);
        if (cal) { float u = x - c[0], v = y - c[1]; x = W[0][0] * u + W[0][1] * v; y = W[1][0] * u + W[1][1] * v; }
        // forward up the picture, starboard to the right
        dot(dc, (lv_coord_t)lroundf(cx + y * k * UI_PX_ASPECT_X), (lv_coord_t)lroundf(cy - x * k), col);
    }
    if (cal) {                                 // the target circle
        float r = R * k;
        lv_point_t prev = polar(cx, cy, r, 0);
        for (int d = 10; d <= 360; d += 10) { lv_point_t p = polar(cx, cy, r, d); line(dc, prev, p, DIM, 1); prev = p; }
    }
}

static void pic_draw_cb(lv_event_t* e) {
    lv_obj_t* obj = lv_event_get_target(e);
    lv_draw_ctx_t* dc = lv_event_get_draw_ctx(e);
    lv_area_t a; lv_obj_get_coords(obj, &a);
    const float cx = (a.x1 + a.x2) / 2.0f, cy = (a.y1 + a.y2) / 2.0f;
    const ImuCalView& v = g_view;
    const lv_color_t W = lv_color_white();

    if (v.step == 1) {
        // Boat side-on on calm water, with a level bubble
        lv_coord_t wy = a.y1 + 190;
        lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d); d.bg_color = LV_COLOR_MAKE(0x15, 0x4C, 0x79); d.bg_opa = LV_OPA_COVER;
        lv_area_t water = {a.x1, wy, a.x2, a.y2};
        lv_draw_rect(dc, &d, &water);
        lv_point_t hull[4] = {{(lv_coord_t)(a.x1 + 40), (lv_coord_t)(wy - 35)}, {(lv_coord_t)(a.x2 - 40), (lv_coord_t)(wy - 35)},
                              {(lv_coord_t)(a.x2 - 70), (lv_coord_t)(wy + 10)}, {(lv_coord_t)(a.x1 + 75), (lv_coord_t)(wy + 10)}};
        poly(dc, hull, 4, W);
        lv_area_t cabin = {(lv_coord_t)(cx - 45), (lv_coord_t)(wy - 80), (lv_coord_t)(cx + 30), (lv_coord_t)(wy - 35)};
        d.bg_color = DIM; lv_draw_rect(dc, &d, &cabin);
        line(dc, {(lv_coord_t)cx, (lv_coord_t)(a.y1 + 20)}, {(lv_coord_t)cx, (lv_coord_t)(wy - 80)}, W, 3);
        // Level bubble, filling as the boat holds still
        lv_area_t tube = {(lv_coord_t)(cx - 90), (lv_coord_t)(a.y2 - 60), (lv_coord_t)(cx + 90), (lv_coord_t)(a.y2 - 30)};
        d.bg_color = LV_COLOR_MAKE(0x1B, 0x3A, 0x22); d.radius = 15; lv_draw_rect(dc, &d, &tube);
        lv_area_t fill = {tube.x1, tube.y1, (lv_coord_t)(tube.x1 + (tube.x2 - tube.x1) * v.level_pct / 100), tube.y2};
        d.bg_color = GREEN; lv_draw_rect(dc, &d, &fill);
        text(dc, a.x1, (lv_coord_t)(a.y2 - 55), a.x2, "still", &inter_16, W);
        return;
    }
    if (v.step == 2) {
        // Ring of 36 headings, filled as they're covered; the boat where it points
        const float r1 = 138, r0 = 116;
        for (int i = 0; i < 36; i++) {
            lv_color_t c = v.sector_hits[i] >= 2 ? GREEN : v.sector_hits[i] ? DKGREEN : PALE;
            lv_point_t p[4] = {polar(cx, cy, r1, i * 10.0f + 0.5f), polar(cx, cy, r1, i * 10.0f + 9.5f),
                               polar(cx, cy, r0, i * 10.0f + 9.5f), polar(cx, cy, r0, i * 10.0f + 0.5f)};
            poly(dc, p, 4, c);
        }
        float h = v.angle_deg;
        lv_point_t b[3] = {polar(cx, cy, 104, h), polar(cx, cy, 86, h - 6), polar(cx, cy, 86, h + 6)};
        poly(dc, b, 3, BLUE);
        // The readings so far: an ellipse, before calibration
        draw_points(dc, cx, cy, 70, false, RED);
        char t[24];
        snprintf(t, sizeof(t), "%.1f / 2", v.turns);
        text(dc, a.x1, (lv_coord_t)(cy - 14), a.x2, t, &inter_24, W);
        return;
    }
    // Step 3: before (red) and after (green)
    draw_points(dc, cx - 70, cy, 62, false, RED);
    draw_points(dc, cx + 75, cy, 62, true, GREEN);
    text(dc, (lv_coord_t)(cx - 140), (lv_coord_t)(a.y2 - 40), (lv_coord_t)cx, "before", &inter_16, DIM);
    text(dc, (lv_coord_t)cx, (lv_coord_t)(a.y2 - 40), (lv_coord_t)(cx + 150), "after", &inter_16, DIM);
}

// ── Building ─────────────────────────────────────────────────────────────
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

static lv_obj_t* button(lv_obj_t* parent, int x, const char* txt, lv_color_t c, lv_event_cb_t cb) {
    lv_obj_t* b = lv_btn_create(parent);
    lv_obj_set_pos(b, x, UI_SCR_H - 66);
    lv_obj_set_size(b, 140, 52);
    lv_obj_set_style_bg_color(b, c, 0);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t* l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &inter_24, 0);
    lv_obj_center(l);
    return b;
}

static void build() {
    g_root = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(g_root);
    lv_obj_set_size(g_root, UI_SCR_W, UI_SCR_H);
    lv_obj_set_style_bg_color(g_root, BG, 0);
    lv_obj_set_style_bg_opa(g_root, LV_OPA_COVER, 0);
    lv_obj_add_flag(g_root, LV_OBJ_FLAG_CLICKABLE);            // stops swipes to the screens below
    lv_obj_clear_flag(g_root, LV_OBJ_FLAG_SCROLLABLE);

    g_title = label(g_root, 20, 12, 760, &inter_24, lv_color_white());
    // What's calibrated: level, compass (filled in by imu_cal_screen_update)
    for (int i = 0; i < 2; i++) {
        g_steps[i] = label(g_root, 20 + i * 385, 52, 375, &inter_16, lv_color_white());
        lv_obj_set_style_bg_opa(g_steps[i], LV_OPA_COVER, 0);
        lv_obj_set_style_radius(g_steps[i], 6, 0);
        lv_obj_set_style_pad_all(g_steps[i], 4, 0);
        lv_obj_set_style_text_align(g_steps[i], LV_TEXT_ALIGN_CENTER, 0);
    }
    g_pic = lv_obj_create(g_root);
    lv_obj_remove_style_all(g_pic);
    lv_obj_set_pos(g_pic, 20, 92);
    lv_obj_set_size(g_pic, 300, 300);
    lv_obj_clear_flag(g_pic, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(g_pic, pic_draw_cb, LV_EVENT_DRAW_MAIN, NULL);

    g_text = label(g_root, 340, 92, 440, &inter_24, lv_color_white());
    g_hint = label(g_root, 340, 290, 440, &inter_24, AMBER);
    g_bar = lv_bar_create(g_root);
    lv_obj_set_pos(g_bar, 340, 352);
    lv_obj_set_size(g_bar, 440, 22);
    lv_bar_set_range(g_bar, 0, 100);
    lv_obj_set_style_bg_color(g_bar, PALE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(g_bar, GREEN, LV_PART_INDICATOR);
    g_prog = label(g_root, 340, 380, 440, &inter_16, DIM);

    g_btn_cancel = button(g_root, 340, "Cancel", LV_COLOR_MAKE(0x55, 0x55, 0x55), [](lv_event_t*) { imu_cal_cancel(); });
    g_btn_retry  = button(g_root, 490, "Retry",  LV_COLOR_MAKE(0x8D, 0x6E, 0x00), [](lv_event_t*) { imu_cal_retry(); });
    g_btn_save   = button(g_root, 640, "Save",   GREEN, [](lv_event_t*) { imu_cal_save(); });
}

static void set_text_if_changed(lv_obj_t* l, const char* t) {
    if (strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}
static void show(lv_obj_t* o, bool on) {
    if (on) lv_obj_clear_flag(o, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

void imu_cal_screen_update() {
    static uint32_t last = 0;
    uint32_t now = millis();
    if (now - last < 200) return;            // 5 times a second
    last = now;

    ImuCalView v;
    imu_cal_view(&v);
    if (v.state == IMU_CAL_IDLE) {
        if (g_root) { lv_obj_del(g_root); g_root = nullptr; }
        return;
    }
    if (!g_root) build();

    set_text_if_changed(g_title, v.title);
    set_text_if_changed(g_text, v.text);
    set_text_if_changed(g_hint, v.hint);
    // Status of each part: in progress (blue), calibrated (green), not (grey)
    {
        bool lvl_now = v.state == IMU_CAL_LEVEL;
        bool cmp_now = v.state == IMU_CAL_SWING || v.state == IMU_CAL_REVIEW || v.state == IMU_CAL_FAILED;
        char b[64];
        snprintf(b, sizeof(b), "Level & still: %s", lvl_now ? "in progress" : v.level_saved ? "calibrated" : "not calibrated");
        set_text_if_changed(g_steps[0], b);
        lv_obj_set_style_bg_color(g_steps[0], lvl_now ? BLUE : v.level_saved ? GREEN : PALE, 0);
        if (cmp_now) snprintf(b, sizeof(b), "Compass: in progress (step %d of 2)", v.step == 2 ? 1 : 2);
        else snprintf(b, sizeof(b), "Compass: %s", v.compass_saved ? "calibrated" : "not calibrated");
        set_text_if_changed(g_steps[1], b);
        lv_obj_set_style_bg_color(g_steps[1], cmp_now ? BLUE : v.compass_saved ? GREEN : PALE, 0);
    }
    lv_bar_set_value(g_bar, v.progress, LV_ANIM_OFF);
    char p[96];
    if (v.state == IMU_CAL_LEVEL) snprintf(p, sizeof(p), "Holding still: %d%%", v.level_pct);
    else if (v.state == IMU_CAL_SWING) snprintf(p, sizeof(p), "%.1f of 2 turns, %d of 36 headings   (%d%%)", v.turns, v.sectors, v.progress);
    else if (v.state == IMU_CAL_REVIEW) snprintf(p, sizeof(p), "Fit: %s   (100%%)", v.quality);
    else snprintf(p, sizeof(p), " ");
    set_text_if_changed(g_prog, p);
    show(g_btn_retry, v.state == IMU_CAL_REVIEW || v.state == IMU_CAL_FAILED);
    show(g_btn_save, v.state == IMU_CAL_REVIEW);
    set_text_if_changed(lv_obj_get_child(g_btn_cancel, 0),
                        v.state == IMU_CAL_FAILED || v.state == IMU_CAL_DONE ? "Close" : "Cancel");

    // Picture: redraw when anything on it changed
    bool pic_changed = v.step != g_view.step || v.level_pct != g_view.level_pct ||
                       fabsf(v.angle_deg - g_view.angle_deg) > 0.5f || fabsf(v.turns - g_view.turns) > 0.01f ||
                       v.state != g_view.state || memcmp(v.sector_hits, g_view.sector_hits, sizeof(v.sector_hits)) != 0;
    g_view = v;
    if (pic_changed) lv_obj_invalidate(g_pic);
}
