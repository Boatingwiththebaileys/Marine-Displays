// plot_draw.h — drawing the AIS radar and the anchor map
//
// Both are drawn straight onto the screen from an LV_EVENT_DRAW_MAIN handler,
// and redraw only the areas around what has changed. They used to be canvases
// repainted and sent to the panel whole; the canvas and the frame buffer are
// both in PSRAM, which the panel is reading all the while.
#pragma once

#include "lvgl.h"
#include "ui.h"
#include <math.h>

// r pixels from the centre, deg clockwise from up. x distances are scaled so
// circles are round on the glass (see ui.h).
static inline lv_point_t plot_polar(float r, float deg) {
    const float a = deg * 0.01745329252f;
    return { (lv_coord_t)lroundf(r * sinf(a) * UI_PX_ASPECT_X), (lv_coord_t)-lroundf(r * cosf(a)) };
}

static inline lv_point_t plot_add(const lv_point_t& a, const lv_point_t& b) {
    return { (lv_coord_t)(a.x + b.x), (lv_coord_t)(a.y + b.y) };
}

// A line from a to b, both relative to o
static inline void plot_line(lv_draw_ctx_t* ctx, const lv_draw_line_dsc_t* dsc, const lv_point_t& o,
                             const lv_point_t& a, const lv_point_t& b) {
    const lv_point_t p = plot_add(o, a), q = plot_add(o, b);
    lv_draw_line(ctx, dsc, &p, &q);
}

// A circle, round on the glass (LVGL's own can't be). Short lines: long enough
// that rounding their ends to whole pixels doesn't show, short enough to be
// within a quarter of a pixel of round.
struct PlotRing {
    int steps;                          // 0 = not made yet
    lv_point_t p[65];
    void make(float r) {
        steps = 4 * (int)ceilf(1.11f * sqrtf(r));
        if (steps > 64) steps = 64;
        for (int i = 0; i <= steps; i++) p[i] = plot_polar(r, 360.0f * i / steps);
    }
    void draw(lv_draw_ctx_t* ctx, const lv_draw_line_dsc_t* dsc, const lv_point_t& centre) const {
        for (int i = 0; i < steps; i++) plot_line(ctx, dsc, centre, p[i], p[i + 1]);
    }
};

// Areas to redraw, relative to the object. LVGL keeps 32 at most, and redraws
// the whole screen if there are more; beyond half of that (an AIS plot turning
// moves every target) it's one area around them all.
struct DirtyAreas {
    lv_area_t a[16];
    int count = 0;
    lv_area_t all;
    void add(const lv_area_t& r) {
        if (count == 0) all = r; else _lv_area_join(&all, &all, &r);
        if (count < 16) a[count] = r;
        count++;
    }
    void add(const lv_point_t* p, int n, int margin) { if (n > 0) add(bounds(p, n, margin)); }
    static lv_area_t bounds(const lv_point_t* p, int n, int margin) {
        lv_area_t r = { p[0].x, p[0].y, p[0].x, p[0].y };
        for (int i = 1; i < n; i++) {
            r.x1 = LV_MIN(r.x1, p[i].x); r.x2 = LV_MAX(r.x2, p[i].x);
            r.y1 = LV_MIN(r.y1, p[i].y); r.y2 = LV_MAX(r.y2, p[i].y);
        }
        r.x1 -= margin; r.y1 -= margin; r.x2 += margin; r.y2 += margin;
        return r;
    }
    void flush(lv_obj_t* obj) {
        const int k = count <= 16 ? count : 1;
        for (int i = 0; i < k; i++) {
            lv_area_t r = count <= 16 ? a[i] : all;
            lv_area_move(&r, obj->coords.x1, obj->coords.y1);
            lv_obj_invalidate_area(obj, &r);
        }
    }
};
