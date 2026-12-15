/*
 * Wind screen for the 4.2" RLCD: a black-and-white version of the 4" Square's
 * Wind screen.
 *
 *   Dial:    0-180° each side of the bow, close-hauled zones (20-60°): solid
 *            band to starboard, outlined band to port (the Square uses green
 *            and red). Apparent wind is a solid pointer with an "A" badge,
 *            true wind an outlined pointer with a "T" badge.
 *   Centre:  apparent wind speed.
 *   Corners: AWA and TWA (with P / S) at the top; TWS and TWD at the bottom,
 *            or any data the user picks for the bottom two.
 *
 * True wind (and its direction) is worked out here when the network only sends
 * apparent wind, the same way as on the Square, and marked with a dot. Wind data
 * older than 5 seconds shows "--". The drift arrow is left out.
 */

#include "rlcd_wind.h"
#include "signalk_config.h"
#include "unit_convert.h"
#include "value_format.h"
#include <lvgl.h>
#include <Arduino.h>
#include <math.h>

LV_FONT_DECLARE(inter_16);
LV_FONT_DECLARE(inter_24);
LV_FONT_DECLARE(inter_36);
LV_FONT_DECLARE(inter_48);

// ─── Geometry (400×300) ─────────────────────────────────────────────────────
#define W_CX        200
#define W_CY        154
#define W_R         136            // outer edge of the dial
#define W_MARGIN     16            // room around the dial for the bow marker
#define W_ZONE_W     10            // close-hauled band width
#define W_TICK_OUT  (W_R - 12)
#define W_TICK_MAJ  (W_R - 26)
#define W_TICK_MIN  (W_R - 19)
#define W_LABEL_R   (W_R - 40)
#define W_TIP       (W_R - 12)     // pointer tip reaches into the scale
#define W_HEAD      (W_R - 36)     // back of the pointer head
#define W_HEAD_HALF   9
#define W_TAIL      (W_R - 48)     // pointers stay near the rim, clear of the
#define W_BADGE     (W_R - 59)     // wind speed in the middle
#define W_BADGE_R    11
#define W_STALE_MS 5000            // wind data older than this shows "--"

static lv_obj_t* dial = NULL;
static lv_obj_t* aws_lbl = NULL;   // "AWS kn"
static lv_obj_t* aws_val = NULL;
static lv_obj_t* corner_lbl[4] = {};   // AWA, TWA, bottom-left, bottom-right
static lv_obj_t* corner_val[4] = {};
static lv_obj_t* corner_dot[4] = {};
static lv_obj_t* corner_side[2] = {};  // P / S beside AWA and TWA, a size smaller
static int corner_vy[4] = {};           // value row top for each corner   // shown when the display worked the value out
static float awa_shown = NAN, twa_shown = NAN;   // pointer angles drawn (-180..180)

static void set_if_changed(lv_obj_t* l, const char* t) {
    if (!l || !t) return;
    const char* cur = lv_label_get_text(l);
    if (cur && strcmp(cur, t) == 0) return;
    lv_label_set_text(l, t);
}

static float norm360(float a) { a = fmodf(a, 360.0f); return a < 0 ? a + 360.0f : a; }
static float norm180(float a) { a = norm360(a); return a > 180.0f ? a - 360.0f : a; }
static float deg(float rad)   { return isnan(rad) ? NAN : rad * 180.0f / (float)M_PI; }
static bool ok(float v)       { return !isnan(v); }

// Point on the dial: bearing off the bow (0 = up, clockwise), radius r
static lv_point_t dial_pt(const lv_point_t& c, float bearing, float r) {
    float t = bearing * (float)M_PI / 180.0f;
    return {(lv_coord_t)lroundf(c.x + r * sinf(t)), (lv_coord_t)lroundf(c.y - r * cosf(t))};
}

// LVGL arc angles: 0 = 3 o'clock, clockwise
static uint16_t arc_angle(float bearing) { return (uint16_t)lroundf(norm360(bearing - 90.0f)); }

static void draw_line(lv_draw_ctx_t* ctx, lv_point_t a, lv_point_t b, int w, lv_color_t col) {
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = col;
    d.width = w;
    d.round_start = d.round_end = 1;
    lv_draw_line(ctx, &d, &a, &b);
}

static void draw_arc(lv_draw_ctx_t* ctx, const lv_point_t& c, int r, float b0, float b1, int w) {
    lv_draw_arc_dsc_t d;
    lv_draw_arc_dsc_init(&d);
    d.color = lv_color_black();
    d.width = w;
    lv_draw_arc(ctx, &d, &c, r, arc_angle(b0), arc_angle(b1));
}

static void draw_text(lv_draw_ctx_t* ctx, lv_point_t at, const char* txt, const lv_font_t* f,
                      lv_color_t col) {
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.color = col;
    d.font = f;
    d.align = LV_TEXT_ALIGN_CENTER;
    lv_area_t a = {(lv_coord_t)(at.x - 20), (lv_coord_t)(at.y - f->line_height / 2),
                   (lv_coord_t)(at.x + 20), (lv_coord_t)(at.y + f->line_height / 2)};
    lv_draw_label(ctx, &d, &a, txt, NULL);
}

// Pointer at a wind angle: solid (apparent) or outlined (true), badge at the back
static void draw_pointer(lv_draw_ctx_t* ctx, const lv_point_t& c, float angle, bool solid,
                         const char* letter) {
    lv_color_t black = lv_color_black(), white = lv_color_white();
    lv_point_t tip  = dial_pt(c, angle, W_TIP);
    lv_point_t head = dial_pt(c, angle, W_HEAD);
    lv_point_t tail = dial_pt(c, angle, W_TAIL);
    float t = angle * (float)M_PI / 180.0f;
    lv_coord_t px = (lv_coord_t)lroundf(cosf(t) * W_HEAD_HALF), py = (lv_coord_t)lroundf(sinf(t) * W_HEAD_HALF);
    lv_point_t tri[3] = {tip, {(lv_coord_t)(head.x + px), (lv_coord_t)(head.y + py)},
                              {(lv_coord_t)(head.x - px), (lv_coord_t)(head.y - py)}};

    draw_line(ctx, head, tail, 5, black);
    lv_draw_rect_dsc_t fill;
    lv_draw_rect_dsc_init(&fill);
    fill.bg_color = solid ? black : white;
    fill.bg_opa = LV_OPA_COVER;
    lv_draw_polygon(ctx, &fill, tri, 3);
    for (int i = 0; i < 3; i++) draw_line(ctx, tri[i], tri[(i + 1) % 3], 3, black);

    lv_point_t b = dial_pt(c, angle, W_BADGE);
    lv_draw_rect_dsc_t bd;
    lv_draw_rect_dsc_init(&bd);
    bd.radius = LV_RADIUS_CIRCLE;
    bd.bg_color = solid ? black : white;
    bd.bg_opa = LV_OPA_COVER;
    bd.border_color = black;
    bd.border_width = 2;
    bd.border_opa = LV_OPA_COVER;
    lv_area_t ba = {(lv_coord_t)(b.x - W_BADGE_R), (lv_coord_t)(b.y - W_BADGE_R),
                    (lv_coord_t)(b.x + W_BADGE_R), (lv_coord_t)(b.y + W_BADGE_R)};
    lv_draw_rect(ctx, &bd, &ba);
    draw_text(ctx, b, letter, &inter_16, solid ? white : black);
}

static void dial_draw_cb(lv_event_t* e) {
    lv_draw_ctx_t* ctx = lv_event_get_draw_ctx(e);
    lv_obj_t* obj = lv_event_get_target(e);
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    lv_point_t c = {(lv_coord_t)(a.x1 + W_R + W_MARGIN), (lv_coord_t)(a.y1 + W_R + W_MARGIN)};
    lv_color_t black = lv_color_black();

    // Dial edge and bow marker
    draw_arc(ctx, c, W_R, 0, 359.9f, 3);
    lv_draw_rect_dsc_t fill;
    lv_draw_rect_dsc_init(&fill);
    fill.bg_color = black;
    fill.bg_opa = LV_OPA_COVER;
    lv_point_t bow[3] = {{(lv_coord_t)(c.x - 8), (lv_coord_t)(c.y - W_R - 13)},
                         {(lv_coord_t)(c.x + 8), (lv_coord_t)(c.y - W_R - 13)},
                         {c.x, (lv_coord_t)(c.y - W_R - 1)}};
    lv_draw_polygon(ctx, &fill, bow, 3);

    // Close-hauled zones: solid to starboard, outlined to port
    draw_arc(ctx, c, W_R - 1, 20, 60, W_ZONE_W);
    draw_arc(ctx, c, W_R - 1, 300, 340, 2);
    draw_arc(ctx, c, W_R - W_ZONE_W + 1, 300, 340, 2);
    for (float b : {300.0f, 340.0f})
        draw_line(ctx, dial_pt(c, b, W_R - 1), dial_pt(c, b, W_R - W_ZONE_W), 2, black);

    // Ticks every 10°, longer every 30°, numbered 30-180 each side
    for (int b = 10; b < 360; b += 10) {
        bool major = (b % 30 == 0);
        draw_line(ctx, dial_pt(c, b, W_TICK_OUT), dial_pt(c, b, major ? W_TICK_MAJ : W_TICK_MIN),
                  major ? 3 : 2, black);
        if (major) {
            char t[8];
            snprintf(t, sizeof(t), "%d", b <= 180 ? b : 360 - b);
            draw_text(ctx, dial_pt(c, b, W_LABEL_R), t, &inter_16, black);
        }
    }

    // Pointers: true first, apparent on top
    if (ok(twa_shown)) draw_pointer(ctx, c, twa_shown, false, "T");
    if (ok(awa_shown)) draw_pointer(ctx, c, awa_shown, true, "A");
}

static lv_obj_t* make_label(lv_obj_t* parent, const lv_font_t* f, const char* t) {
    lv_obj_t* l = lv_label_create(parent);
    lv_label_set_text(l, t);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, lv_color_black(), 0);
    return l;
}

void rlcd_wind_reset() {
    dial = aws_lbl = aws_val = NULL;
    for (int i = 0; i < 4; i++) corner_lbl[i] = corner_val[i] = corner_dot[i] = NULL;
    corner_side[0] = corner_side[1] = NULL;
    awa_shown = twa_shown = NAN;
}

void rlcd_wind_create(lv_obj_t* scr, const RlcdScreenConfig& cfg) {
    (void)cfg;
    rlcd_wind_reset();
    dial = lv_obj_create(scr);
    lv_obj_remove_style_all(dial);
    int sz = 2 * (W_R + W_MARGIN);
    lv_obj_set_size(dial, sz, sz);
    lv_obj_set_pos(dial, W_CX - sz / 2, W_CY - sz / 2);
    lv_obj_clear_flag(dial, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(dial, dial_draw_cb, LV_EVENT_DRAW_MAIN_END, NULL);

    // Apparent wind speed in the middle
    aws_lbl = make_label(scr, &inter_16, "AWS");
    lv_obj_set_width(aws_lbl, 120);
    lv_obj_set_style_text_align(aws_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(aws_lbl, W_CX - 60, W_CY - 42);
    aws_val = make_label(scr, &inter_48, "--");
    lv_obj_set_width(aws_val, 130);
    lv_obj_set_style_text_align(aws_val, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(aws_val, W_CX - 65, W_CY - 22);

    // Corners: label above value; right-hand ones aligned to the right edge
    for (int i = 0; i < 4; i++) {
        bool right = (i % 2) == 1, bottom = i >= 2;
        corner_lbl[i] = make_label(scr, &inter_16, "");
        corner_val[i] = make_label(scr, &inter_36, "--");
        // Top: value first, name under it (the dial is narrowest at the very
        // top, leaving room for "148° S"). Bottom: name, then value.
        int ly, vy;
        if (bottom) {
            ly = 300 - 4 - inter_36.line_height - inter_16.line_height;
            vy = ly + inter_16.line_height - 2;
        } else {
            vy = 2;
            ly = vy + inter_36.line_height - 4;
        }
        corner_vy[i] = vy;
        if (!bottom) {
            // AWA / TWA: placed with their P / S by place_angle()
            corner_side[i] = make_label(scr, &inter_24, "");
            if (right) lv_obj_align(corner_lbl[i], LV_ALIGN_TOP_RIGHT, -8, ly);
            else       lv_obj_set_pos(corner_lbl[i], 8, ly);
        } else if (right) {
            lv_obj_align(corner_lbl[i], LV_ALIGN_TOP_RIGHT, -8, ly);
            lv_obj_align(corner_val[i], LV_ALIGN_TOP_RIGHT, -8, vy);
        } else {
            lv_obj_set_pos(corner_lbl[i], 8, ly);
            lv_obj_set_pos(corner_val[i], 8, vy);
        }
    }
    // Dot beside the name: the display worked this value out (the Square's "calc")
    for (int i = 0; i < 4; i++) {
        lv_obj_t* d = lv_obj_create(scr);
        lv_obj_remove_style_all(d);
        lv_obj_set_size(d, 7, 7);
        lv_obj_set_style_radius(d, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(d, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
        lv_obj_add_flag(d, LV_OBJ_FLAG_HIDDEN);
        corner_dot[i] = d;
    }
    set_if_changed(corner_lbl[0], "AWA");
    set_if_changed(corner_lbl[1], "TWA");
}

// AWA / TWA corner: the angle ("148°"), then P or S a size smaller on the same
// baseline ("0°" / "180°" have no side). Left corner from the left edge,
// right corner ending at the right edge.
static void place_angle(int i, float a) {
    lv_obj_t* v = corner_val[i];
    lv_obj_t* sd = corner_side[i];
    if (!v || !sd) return;
    char num[16];
    const char* side = "";
    if (!ok(a)) {
        snprintf(num, sizeof(num), "--");
    } else {
        int d = (int)lroundf(fabsf(a));
        snprintf(num, sizeof(num), "%d\xC2\xB0", d);
        if (d != 0 && d != 180) side = a > 0 ? "S" : "P";
    }
    set_if_changed(v, num);
    set_if_changed(sd, side);
    lv_point_t vs, ss;
    lv_txt_get_size(&vs, num, &inter_36, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    lv_txt_get_size(&ss, side, &inter_24, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    int gap = side[0] ? 4 : 0;
    int vy = corner_vy[i];
    // Same baseline: bottoms differ by the fonts' baseline offsets
    int sy = vy + (inter_36.line_height - inter_36.base_line) - (inter_24.line_height - inter_24.base_line);
    int vx = (i == 0) ? 8 : 392 - (vs.x + gap + ss.x);
    if (lv_obj_get_x(v) != vx || lv_obj_get_y(v) != vy) lv_obj_set_pos(v, vx, vy);
    int sx = vx + vs.x + gap;
    if (lv_obj_get_x(sd) != sx || lv_obj_get_y(sd) != sy) lv_obj_set_pos(sd, sx, sy);
}

// Room beside the dial for a corner value (measured against the dial edge)
static const int corner_room[4] = {117, 117, 105, 105};

// Corner value; drops to a smaller font if it's too wide to clear the dial
static void set_corner_val(int i, const char* t) {
    lv_obj_t* l = corner_val[i];
    if (!l || !t) return;
    lv_point_t sz;
    lv_txt_get_size(&sz, t, &inter_36, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    const lv_font_t* f = (sz.x <= corner_room[i]) ? &inter_36 : &inter_24;
    if (lv_obj_get_style_text_font(l, 0) != f) lv_obj_set_style_text_font(l, f, 0);
    set_if_changed(l, t);
}

// Show or hide the "worked out" dot beside a corner's name
static void set_calc(int i, bool on) {
    lv_obj_t* d = corner_dot[i];
    if (!d) return;
    if (on) {
        lv_obj_update_layout(corner_lbl[i]);
        bool right = (i % 2) == 1;
        lv_obj_align_to(d, corner_lbl[i], right ? LV_ALIGN_OUT_LEFT_MID : LV_ALIGN_OUT_RIGHT_MID,
                        right ? -6 : 6, 0);
    }
    if (on == lv_obj_has_flag(d, LV_OBJ_FLAG_HIDDEN)) {
        if (on) lv_obj_clear_flag(d, LV_OBJ_FLAG_HIDDEN);
        else    lv_obj_add_flag(d, LV_OBJ_FLAG_HIDDEN);
    }
}

static void custom_field(int i, const char* path) {
    char b[48];
    String txt;
    String name = get_sensor_description_by_path(path);
    if (name.length() == 0) {
        const char* dot = strrchr(path, '.');
        name = dot ? dot + 1 : path;
    }
    if (wind_angle_text(path, txt) || get_sensor_text_by_path(path, txt)) {
        set_corner_val(i, txt.c_str());
        set_if_changed(corner_lbl[i], name.c_str());
        return;
    }
    float v = get_sensor_value_by_path(path);
    String unit;
    float cv = ok(v) ? convert_unit(v, get_sensor_unit_by_path(path), String(path), unit) : NAN;
    if (!ok(v)) convert_unit(0.0f, get_sensor_unit_by_path(path), String(path), unit);
    format_reading(b, sizeof(b), cv, unit.c_str());
    set_corner_val(i, b);
    String lbl = unit.length() ? name + " " + unit : name;
    set_if_changed(corner_lbl[i], lbl.c_str());
}

void rlcd_wind_update(const RlcdScreenConfig& cfg) {
    if (!dial) return;
    auto fresh = [](const char* p) { return get_sensor_value_fresh(String(p), W_STALE_MS); };

    float awa = deg(fresh("environment.wind.angleApparent"));
    float aws = fresh("environment.wind.speedApparent");
    float twa_in = deg(fresh("environment.wind.angleTrueWater"));
    float tws_in = fresh("environment.wind.speedTrue");
    float twd_in = deg(fresh("environment.wind.directionTrue"));
    float hdg_true = deg(fresh("navigation.headingTrue"));
    float hdg_mag  = deg(fresh("navigation.headingMagnetic"));
    float var      = deg(fresh("navigation.magneticVariation"));
    float stw = fresh("navigation.speedThroughWater");
    float sog = fresh("navigation.speedOverGround");
    float cog = deg(fresh("navigation.courseOverGroundTrue"));

    // Heading: true if possible (magnetic + variation), else magnetic
    float hdg_t = ok(hdg_true) ? hdg_true : (ok(hdg_mag) && ok(var) ? norm360(hdg_mag + var) : NAN);

    // Apparent wind
    awa = ok(awa) ? norm180(awa) : NAN;

    // True wind: from the network, else worked out from apparent wind and boat speed
    float twa = NAN, tws = NAN;
    bool true_calc = false, over_ground = false;
    if (ok(twa_in) && ok(tws_in)) {
        twa = norm180(twa_in); tws = tws_in;
    } else if (ok(awa) && ok(aws)) {
        float v = stw;
        if (!ok(v) && ok(sog)) { v = sog; over_ground = true; }
        if (ok(v)) {
            float ar = awa * (float)M_PI / 180.0f;
            float tx = aws * cosf(ar) - v;
            float ty = aws * sinf(ar);
            tws = sqrtf(tx * tx + ty * ty);
            twa = (tws < 0.01f) ? 0.0f : atan2f(ty, tx) * 180.0f / (float)M_PI;
            true_calc = true;
        }
    }

    // True wind direction
    float twd = NAN;
    bool twd_mag = false, twd_calc = false;
    if (ok(twd_in)) {
        twd = norm360(twd_in);
    } else if (ok(twa)) {
        if (over_ground && ok(cog))  twd = norm360(cog + twa);
        else if (ok(hdg_t))          twd = norm360(hdg_t + twa);
        else if (ok(hdg_mag))      { twd = norm360(hdg_mag + twa); twd_mag = true; }
        else if (ok(cog))            twd = norm360(cog + twa);
        twd_calc = ok(twd);
    }

    // Text
    char b[32];
    snprintf(b, sizeof(b), "AWS %s", speed_unit_label());
    set_if_changed(aws_lbl, b);
    format_reading(b, sizeof(b), ok(aws) ? convert_speed(aws) : NAN, speed_unit_label());
    set_if_changed(aws_val, b);

    place_angle(0, awa);
    place_angle(1, twa);
    set_calc(0, false);
    set_calc(1, true_calc && ok(twa));

    // Bottom fields: true wind speed and direction, or the user's own data
    if (cfg.wind_bl_path[0]) {
        custom_field(2, cfg.wind_bl_path);
        set_calc(2, false);
    } else {
        format_reading(b, sizeof(b), ok(tws) ? convert_speed(tws) : NAN, speed_unit_label());
        set_corner_val(2, b);
        snprintf(b, sizeof(b), "TWS %s", speed_unit_label());
        set_if_changed(corner_lbl[2], b);
        set_calc(2, true_calc && ok(tws));
    }
    if (cfg.wind_br_path[0]) {
        custom_field(3, cfg.wind_br_path);
        set_calc(3, false);
    } else {
        if (ok(twd)) snprintf(b, sizeof(b), "%03d\xC2\xB0", ((int)lroundf(twd)) % 360);
        else         snprintf(b, sizeof(b), "--");
        set_corner_val(3, b);
        snprintf(b, sizeof(b), "TWD \xC2\xB0%s", twd_mag ? "M" : "T");
        set_if_changed(corner_lbl[3], b);
        set_calc(3, twd_calc);
    }

    // Pointers: redraw the dial only when one moves by a whole degree
    float awa_r = ok(awa) ? roundf(awa) : NAN, twa_r = ok(twa) ? roundf(twa) : NAN;
    bool changed = (ok(awa_r) != ok(awa_shown)) || (ok(twa_r) != ok(twa_shown)) ||
                   (ok(awa_r) && awa_r != awa_shown) || (ok(twa_r) && twa_r != twa_shown);
    if (changed) {
        awa_shown = awa_r;
        twa_shown = twa_r;
        lv_obj_invalidate(dial);
    }
}
