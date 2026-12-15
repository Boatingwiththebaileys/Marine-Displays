// round_wind_display.cpp — Wind screen for the Round displays, a cut-down
// version of the 4" Square's.
//
//   Dial:    fills the screen, 0-180° each side of the bow, red / green
//            close-hauled zones (20-60°), apparent (A) and true (T) pointers
//            that glide to each reading
//   Middle:  apparent wind speed, with AWA and TWA underneath (side letter
//            a size smaller, green S / red P)
//
// Left out compared with the Square: drift, TWS / TWD and the two custom
// fields (no room inside the dial). True wind is worked out from apparent
// wind and boat speed when the network doesn't send it, and marked "calc".
// Wind data older than 5 seconds shows "--".

#include "round_screens.h"
#include "screen_config_c_api.h"
#include "signalk_config.h"
#include "unit_convert.h"
#include "value_format.h"
#include "ui.h"
#include <Arduino.h>
#include <math.h>
#include <esp_heap_caps.h>

extern const lv_font_t inter_16;
extern const lv_font_t inter_24;
extern const lv_font_t inter_48;
extern const lv_font_t inter_72;

// ─── Geometry (480 × 480 round) ─────────────────────────────────────────────
#define CX            240
#define CY            240
#define R_BAND_OUT    236
#define BAND_W         16
#define R_TICK_OUT    218
#define R_TICK_MAJ    198
#define R_TICK_MIN    206
#define R_LABEL       180
#define R_PTR_TIP     216     // pointer point reaches into the scale
#define R_PTR_BASE    192
#define R_PTR_TAIL    160
#define R_PTR_W         5
#define R_PTR_HEAD     10     // half-width of the pointer head
#define R_BADGE       146     // A / T badge at the back of the pointer
#define BADGE_R        13
#define N_TICKS        36
#define N_LABELS       10
#define WIND_STALE_MS 5000

#define AWS_INK_CY    200     // middle of the AWS digits
#define ANG_INK_BOT   284     // bottom of the AWA / TWA digits
#define ANG_DX         62     // AWA / TWA centres either side of the middle

// ─── Colours (as on the 4" Square) ──────────────────────────────────────────
#define COL_NAVY       lv_color_make(25, 35, 55)
#define COL_SCALE      lv_color_make(150, 170, 200)
#define COL_LABEL      lv_color_make(150, 150, 150)
#define COL_APPARENT   lv_color_make(180, 220, 255)
#define COL_TRUE       lv_color_make(255, 200, 50)
#define COL_PORT       lv_color_make(220, 60, 60)
#define COL_STBD       lv_color_make(60, 190, 90)

const char* const ROUND_WIND_PATHS[] = {
    "environment.wind.angleApparent", "environment.wind.speedApparent",
    "environment.wind.angleTrueWater", "environment.wind.speedTrue",
    "navigation.speedThroughWater", "navigation.speedOverGround",
};
const int ROUND_WIND_PATH_COUNT = sizeof(ROUND_WIND_PATHS) / sizeof(ROUND_WIND_PATHS[0]);

typedef struct {
    lv_obj_t* bg;
    lv_obj_t* dyn;                         // pointers, drawn in a draw event
    lv_obj_t* aws_val;  lv_obj_t* aws_lbl;
    lv_obj_t* awa_val;  lv_obj_t* awa_side; lv_obj_t* awa_lbl;
    lv_obj_t* twa_val;  lv_obj_t* twa_side; lv_obj_t* twa_lbl;
    float awa, twa;                        // as drawn (NAN = hidden)
    float awa_cur, twa_cur;                // gliding position
    float awa_tgt, twa_tgt;                // latest reading
    lv_timer_t* glide;
    uint32_t glide_last;
    lv_point_t tick_pts[N_TICKS][2];
} WindScreen;

static WindScreen* w = NULL;               // allocated in PSRAM on first use

// ─── Helpers ────────────────────────────────────────────────────────────────
static lv_obj_t* screen_obj(int n) {
    switch (n) {
        case 0: return ui_Screen1;  case 1: return ui_Screen2;
        case 2: return ui_Screen3;  case 3: return ui_Screen4;
        case 4: return ui_Screen5;  default: return NULL;
    }
}

static float norm360(float a) { a = fmodf(a, 360.0f); return a < 0 ? a + 360.0f : a; }
static float norm180(float a) { a = norm360(a); return a > 180.0f ? a - 360.0f : a; }
static bool ok(float v) { return !isnan(v); }

static lv_point_t polar(float deg, float r) {
    float rad = deg * (float)M_PI / 180.0f;
    lv_point_t p = { (lv_coord_t)lroundf(CX + r * sinf(rad)), (lv_coord_t)lroundf(CY - r * cosf(rad)) };
    return p;
}

static lv_point_t polar_side(float deg, float r, float side) {
    float rad = deg * (float)M_PI / 180.0f;
    lv_point_t p = { (lv_coord_t)lroundf(CX + r * sinf(rad) + side * cosf(rad)),
                     (lv_coord_t)lroundf(CY - r * cosf(rad) + side * sinf(rad)) };
    return p;
}

static lv_obj_t* make_label(lv_obj_t* parent, const lv_font_t* f, lv_color_t c, const char* t) {
    lv_obj_t* l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_label_set_text(l, t);
    return l;
}

static void set_if_changed(lv_obj_t* l, const char* t) {
    if (l && strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}

static lv_obj_t* make_arc(lv_obj_t* parent, uint16_t start, uint16_t end, lv_color_t col) {
    lv_obj_t* a = lv_arc_create(parent);
    lv_obj_set_size(a, R_BAND_OUT * 2, R_BAND_OUT * 2);
    lv_obj_set_pos(a, CX - R_BAND_OUT, CY - R_BAND_OUT);
    lv_arc_set_bg_angles(a, start, end);
    lv_arc_set_angles(a, start, start);
    lv_obj_remove_style(a, NULL, LV_PART_KNOB);
    lv_obj_set_style_arc_width(a, BAND_W, LV_PART_MAIN);
    lv_obj_set_style_arc_color(a, col, LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(a, false, LV_PART_MAIN);
    lv_obj_set_style_arc_opa(a, LV_OPA_TRANSP, LV_PART_INDICATOR);
    lv_obj_set_style_pad_all(a, 0, 0);
    lv_obj_clear_flag(a, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    return a;
}

// Label y that puts the bottom of its digits at ink_bottom
static int y_for_ink_bottom(const lv_font_t* f, int ink_bottom) {
    lv_font_glyph_dsc_t g;
    int ofs = lv_font_get_glyph_dsc(f, &g, '0', 0) ? g.ofs_y : 0;
    return ink_bottom + ofs - (f->line_height - f->base_line);
}

static int digit_height(const lv_font_t* f) {
    lv_font_glyph_dsc_t g;
    return lv_font_get_glyph_dsc(f, &g, '0', 0) ? g.box_h : f->line_height / 2;
}

// ─── Pointers ───────────────────────────────────────────────────────────────
static void draw_pointer(lv_draw_ctx_t* ctx, float deg, lv_color_t col, const char* letter, float badge_side) {
    lv_draw_line_dsc_t ld;
    lv_draw_line_dsc_init(&ld);
    ld.color = col; ld.width = R_PTR_W; ld.round_start = 1; ld.round_end = 1;
    lv_point_t a = polar(deg, R_PTR_TAIL), b = polar(deg, R_PTR_BASE);
    lv_draw_line(ctx, &ld, &a, &b);

    lv_draw_rect_dsc_t rd;
    lv_draw_rect_dsc_init(&rd);
    rd.bg_color = col; rd.bg_opa = LV_OPA_COVER;
    lv_point_t tri[3] = { polar(deg, R_PTR_TIP), polar_side(deg, R_PTR_BASE - 2, R_PTR_HEAD),
                          polar_side(deg, R_PTR_BASE - 2, -R_PTR_HEAD) };
    lv_draw_triangle(ctx, &rd, tri);

    // Badge at the back of the pointer
    lv_point_t c = polar_side(deg, R_BADGE, badge_side);
    lv_area_t ba = { (lv_coord_t)(c.x - BADGE_R), (lv_coord_t)(c.y - BADGE_R),
                     (lv_coord_t)(c.x + BADGE_R), (lv_coord_t)(c.y + BADGE_R) };
    rd.radius = LV_RADIUS_CIRCLE;
    lv_draw_rect(ctx, &rd, &ba);
    lv_draw_label_dsc_t td;
    lv_draw_label_dsc_init(&td);
    td.color = lv_color_black(); td.font = &inter_16; td.align = LV_TEXT_ALIGN_CENTER;
    lv_area_t ta = { ba.x1, (lv_coord_t)(c.y - 9), ba.x2, (lv_coord_t)(c.y + 9) };
    lv_draw_label(ctx, &td, &ta, letter, NULL);
}

// Pointers within a few degrees: put the badges side by side
static void badge_sides(float twa, float awa, float* t_side, float* a_side) {
    *t_side = *a_side = 0;
    if (ok(twa) && ok(awa)) {
        float d = norm180(twa - awa);
        if (fabsf(d) < 8.0f) {
            *t_side = (d >= 0) ? (BADGE_R + 2) : -(BADGE_R + 2);
            *a_side = -*t_side;
        }
    }
}

static void dyn_draw_cb(lv_event_t* e) {
    int n = (int)(intptr_t)lv_event_get_user_data(e);
    if (!w || n < 0 || n >= NUM_SCREENS) return;
    lv_draw_ctx_t* ctx = lv_event_get_draw_ctx(e);
    float t_side, a_side;
    badge_sides(w[n].twa, w[n].awa, &t_side, &a_side);
    if (ok(w[n].twa)) draw_pointer(ctx, w[n].twa, COL_TRUE, "T", t_side);
    if (ok(w[n].awa)) draw_pointer(ctx, w[n].awa, COL_APPARENT, "A", a_side);   // apparent on top
}

// ─── Redrawing only where the pointers are ──────────────────────────────────
static void grow(lv_area_t& a, lv_point_t p) {
    if (p.x < a.x1) a.x1 = p.x; if (p.x > a.x2) a.x2 = p.x;
    if (p.y < a.y1) a.y1 = p.y; if (p.y > a.y2) a.y2 = p.y;
}
static void pad(lv_area_t& a, int m) { a.x1 -= m; a.y1 -= m; a.x2 += m; a.y2 += m; }

static lv_area_t pointer_area(float deg, float badge_side) {
    lv_point_t c = polar_side(deg, R_BADGE, badge_side);
    lv_area_t a = { c.x, c.y, c.x, c.y };
    pad(a, BADGE_R + 1);
    grow(a, polar(deg, R_PTR_TAIL));
    grow(a, polar(deg, R_PTR_TIP));
    grow(a, polar_side(deg, R_PTR_BASE - 2, R_PTR_HEAD));
    grow(a, polar_side(deg, R_PTR_BASE - 2, -R_PTR_HEAD));
    pad(a, R_PTR_W / 2 + 3);
    return a;
}

static void invalidate_dyn(WindScreen& s, float awa, float twa) {
    float t_side, a_side;
    badge_sides(twa, awa, &t_side, &a_side);
    lv_area_t a;
    if (ok(awa)) { a = pointer_area(awa, a_side); lv_obj_invalidate_area(s.dyn, &a); }
    if (ok(twa)) { a = pointer_area(twa, t_side); lv_obj_invalidate_area(s.dyn, &a); }
}

// ─── Gliding (about 95% of the way to a new reading in a quarter second) ────
#define GLIDE_TAU_MS   70.0f
#define GLIDE_STEP_DEG  0.5f

static float glide_to(float cur, float tgt, float k) {
    if (!ok(tgt)) return NAN;
    if (!ok(cur)) return tgt;
    float d = norm180(tgt - cur);
    if (fabsf(d) < 0.2f) return tgt;
    return norm180(cur + d * k);
}

static bool needs_redraw(float drawn, float cur, float tgt) {
    if (ok(drawn) != ok(cur)) return true;
    if (!ok(cur)) return false;
    float d = fabsf(norm180(cur - drawn));
    return d >= GLIDE_STEP_DEG || (cur == tgt && d > 0.0f);
}

static void glide_cb(lv_timer_t* t) {
    int n = (int)(intptr_t)t->user_data;
    if (!w || n < 0 || n >= NUM_SCREENS || !w[n].dyn) return;
    WindScreen& s = w[n];
    uint32_t dt = lv_tick_elaps(s.glide_last);
    s.glide_last = lv_tick_get();
    float k = 1.0f - expf(-(float)dt / GLIDE_TAU_MS);
    s.awa_cur = glide_to(s.awa_cur, s.awa_tgt, k);
    s.twa_cur = glide_to(s.twa_cur, s.twa_tgt, k);
    if (needs_redraw(s.awa, s.awa_cur, s.awa_tgt) || needs_redraw(s.twa, s.twa_cur, s.twa_tgt)) {
        invalidate_dyn(s, s.awa, s.twa);          // where they were
        s.awa = s.awa_cur; s.twa = s.twa_cur;
        invalidate_dyn(s, s.awa, s.twa);          // where they are now
    }
}

// ─── Angle text: "32°" with a smaller green S / red P beside it ─────────────
static void set_angle(lv_obj_t* val, lv_obj_t* side_lbl, lv_obj_t* name, float deg, int cx,
                      bool force = false) {
    char buf[12];
    const char* side = "";
    if (ok(deg)) {
        float a = norm180(deg);
        int v = (int)lroundf(fabsf(a));
        if (v != 0 && v != 180) side = a > 0 ? "S" : "P";
        snprintf(buf, sizeof(buf), "%d\xc2\xb0", v);
    } else {
        strcpy(buf, "--");
    }
    if (!force && strcmp(lv_label_get_text(val), buf) == 0 && strcmp(lv_label_get_text(side_lbl), side) == 0)
        return;   // nothing changed: leave it alone (no redraw)
    set_if_changed(val, buf);
    set_if_changed(side_lbl, side);
    lv_obj_set_style_text_color(side_lbl, side[0] == 'S' ? COL_STBD : COL_PORT, 0);
    lv_obj_update_layout(val);
    lv_obj_update_layout(side_lbl);
    int gap = side[0] ? 3 : 0;
    int total = lv_obj_get_width(val) + gap + (side[0] ? lv_obj_get_width(side_lbl) : 0);
    int x = cx - total / 2;
    lv_obj_set_pos(val, x, y_for_ink_bottom(&inter_48, ANG_INK_BOT));
    lv_obj_set_pos(side_lbl, x + lv_obj_get_width(val) + gap, y_for_ink_bottom(&inter_24, ANG_INK_BOT));
    lv_obj_update_layout(name);
    lv_obj_set_pos(name, cx - lv_obj_get_width(name) / 2, ANG_INK_BOT + 8);
}

// ─── Create / destroy ───────────────────────────────────────────────────────
void round_wind_create(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;
    if (!w) {
        w = (WindScreen*)heap_caps_calloc(NUM_SCREENS, sizeof(WindScreen), MALLOC_CAP_SPIRAM);
        if (!w) w = (WindScreen*)calloc(NUM_SCREENS, sizeof(WindScreen));
        if (!w) return;
    }
    round_wind_destroy(n);
    lv_obj_t* scr = screen_obj(n);
    if (!scr) return;
    WindScreen& s = w[n];

    // Opaque layer over the gauge (its background, needles and icons)
    s.bg = lv_obj_create(scr);
    lv_obj_remove_style_all(s.bg);
    lv_obj_set_size(s.bg, 480, 480);
    lv_obj_set_pos(s.bg, 0, 0);
    lv_obj_set_style_bg_color(s.bg, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s.bg, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s.bg, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    // Dial band and close-hauled zones (LVGL arc angles: 0 = 3 o'clock, clockwise)
    make_arc(s.bg, 0, 360, COL_NAVY);
    make_arc(s.bg, 210, 250, COL_PORT);    // port 60-20°
    make_arc(s.bg, 290, 330, COL_STBD);    // starboard 20-60°

    // Ticks every 10°, longer every 30°
    for (int i = 0; i < N_TICKS; i++) {
        float deg = i * 10.0f;
        bool major = (i % 3) == 0;
        s.tick_pts[i][0] = polar(deg, major ? R_TICK_MAJ : R_TICK_MIN);
        s.tick_pts[i][1] = polar(deg, R_TICK_OUT);
        lv_obj_t* t = lv_line_create(s.bg);
        lv_line_set_points(t, s.tick_pts[i], 2);
        lv_obj_set_style_line_color(t, COL_SCALE, 0);
        lv_obj_set_style_line_width(t, major ? 3 : 2, 0);
    }

    // Scale numbers: 30-150 each side
    static const int vals[5] = {30, 60, 90, 120, 150};
    for (int i = 0; i < N_LABELS; i++) {
        int v = vals[i % 5];
        char b[8]; snprintf(b, sizeof(b), "%d", v);
        lv_obj_t* l = make_label(s.bg, &inter_24, COL_SCALE, b);
        lv_obj_update_layout(l);
        lv_point_t p = polar(i < 5 ? v : -v, R_LABEL);
        lv_obj_set_pos(l, p.x - lv_obj_get_width(l) / 2, p.y - lv_obj_get_height(l) / 2);
    }

    // AWS in the middle, "AWS kn" above it
    int aws_h = digit_height(&inter_72);
    s.aws_lbl = make_label(s.bg, &inter_24, COL_LABEL, "");
    lv_obj_set_width(s.aws_lbl, 180);
    lv_obj_set_style_text_align(s.aws_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s.aws_lbl, CX - 90, AWS_INK_CY - aws_h / 2 - 12 - inter_24.line_height);
    s.aws_val = make_label(s.bg, &inter_72, lv_color_white(), "--");
    lv_obj_set_width(s.aws_val, 240);
    lv_obj_set_style_text_align(s.aws_val, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s.aws_val, CX - 120, y_for_ink_bottom(&inter_72, AWS_INK_CY + aws_h / 2));

    // AWA left and TWA right underneath, each in its pointer's colour
    s.awa_val  = make_label(s.bg, &inter_48, COL_APPARENT, "--");
    s.awa_side = make_label(s.bg, &inter_24, COL_STBD, "");
    s.awa_lbl  = make_label(s.bg, &inter_16, COL_LABEL, "AWA");
    s.twa_val  = make_label(s.bg, &inter_48, COL_TRUE, "--");
    s.twa_side = make_label(s.bg, &inter_24, COL_STBD, "");
    s.twa_lbl  = make_label(s.bg, &inter_16, COL_LABEL, "TWA");
    set_angle(s.awa_val, s.awa_side, s.awa_lbl, NAN, CX - ANG_DX, true);
    set_angle(s.twa_val, s.twa_side, s.twa_lbl, NAN, CX + ANG_DX, true);

    // Pointers: one full-screen layer drawn in a draw event, on top
    s.dyn = lv_obj_create(s.bg);
    lv_obj_remove_style_all(s.dyn);
    lv_obj_set_size(s.dyn, 480, 480);
    lv_obj_set_pos(s.dyn, 0, 0);
    lv_obj_clear_flag(s.dyn, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(s.dyn, dyn_draw_cb, LV_EVENT_DRAW_MAIN, (void*)(intptr_t)n);

    s.awa = s.twa = s.awa_cur = s.twa_cur = s.awa_tgt = s.twa_tgt = NAN;
    s.glide_last = lv_tick_get();
    s.glide = lv_timer_create(glide_cb, 15, (void*)(intptr_t)n);
}

void round_wind_destroy(int n) {
    if (!w || n < 0 || n >= NUM_SCREENS) return;
    if (w[n].glide) lv_timer_del(w[n].glide);
    if (w[n].bg) lv_obj_del(w[n].bg);
    memset(&w[n], 0, sizeof(w[n]));
}

// ─── Update (called every 100 ms while the screen is showing) ───────────────
static float fresh(const char* p) { return get_fresh_value_by_path(String(p), WIND_STALE_MS); }
static float fresh_deg(const char* p) { float r = fresh(p); return ok(r) ? r * 180.0f / (float)M_PI : NAN; }

void round_wind_update(int n) {
    if (!w || n < 0 || n >= NUM_SCREENS || !w[n].bg) return;
    WindScreen& s = w[n];

    float awa = fresh_deg("environment.wind.angleApparent");
    float aws = fresh("environment.wind.speedApparent");
    float twa_in = fresh_deg("environment.wind.angleTrueWater");
    float tws_in = fresh("environment.wind.speedTrue");
    float stw = fresh("navigation.speedThroughWater");
    float sog = fresh("navigation.speedOverGround");
    awa = ok(awa) ? norm180(awa) : NAN;

    // True wind: from the network, else worked out from apparent wind and boat speed
    float twa = NAN;
    bool calc = false;
    if (ok(twa_in) && ok(tws_in)) {
        twa = norm180(twa_in);
    } else if (ok(awa) && ok(aws)) {
        float v = ok(stw) ? stw : sog;
        if (ok(v)) {
            float ar = awa * (float)M_PI / 180.0f;
            float tx = aws * cosf(ar) - v, ty = aws * sinf(ar);
            twa = (sqrtf(tx * tx + ty * ty) < 0.01f) ? 0.0f : atan2f(ty, tx) * 180.0f / (float)M_PI;
            calc = true;
        }
    }

    char buf[24];
    format_reading(buf, sizeof(buf), ok(aws) ? convert_speed(aws) : NAN, speed_unit_label());
    set_if_changed(s.aws_val, buf);
    snprintf(buf, sizeof(buf), "AWS  %s", speed_unit_label());
    set_if_changed(s.aws_lbl, buf);

    set_angle(s.awa_val, s.awa_side, s.awa_lbl, awa, CX - ANG_DX);
    const char* tl = calc && ok(twa) ? "TWA calc" : "TWA";
    bool tl_changed = strcmp(lv_label_get_text(s.twa_lbl), tl) != 0;
    set_if_changed(s.twa_lbl, tl);
    set_angle(s.twa_val, s.twa_side, s.twa_lbl, twa, CX + ANG_DX, tl_changed);

    s.awa_tgt = awa;
    s.twa_tgt = twa;
}
