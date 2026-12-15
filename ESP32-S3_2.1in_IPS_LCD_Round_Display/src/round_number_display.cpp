// round_number_display.cpp — Single Value screen for the Round displays.
//
//   Name of the value across the top, the reading large in the middle (it
//   steps down a font size if it's too wide for the circle), unit underneath.
//   Wind angles show the side, "45°" with a red P or green S, as on the 4"
//   Square. Text values (e.g. navigation.state "motoring") show as text, with
//   no unit or alarms. Uses the screen's centre-value settings (path, font size, colour),
//   the same ones as Gauge + Value, so no new settings are stored.
//   Optional icon above the name or below the unit: the top gauge's icon and
//   its position (Bottom puts it at the bottom, anything else at the top).
//   Alarm zones are the top gauge's too (min/max, colour, transparent,
//   buzzer): in a zone the icon takes the zone's colour and Transparent
//   hides it; the reading keeps its own colour, as on the gauges. The
//   buzzer is handled in main.cpp.

#include "round_screens.h"
#include "screen_config_c_api.h"
#include "signalk_config.h"
#include "unit_convert.h"
#include "value_format.h"
#include "ui.h"
#include <Arduino.h>
#include <math.h>

extern const lv_font_t inter_24;
extern const lv_font_t inter_bold_32;
extern const lv_font_t inter_48;
extern const lv_font_t inter_72;
extern const lv_font_t inter_96;
extern const lv_font_t inter_120;
extern const lv_font_t inter_144;

#define COL_LABEL  lv_color_make(150, 150, 150)
#define COL_PORT   lv_color_make(220, 60, 60)
#define COL_STBD   lv_color_make(60, 190, 90)
#define MIN_FONT_IDX  2       // 96pt
#define VALUE_MAX_W   400     // widest reading that fits across the middle of the circle
#define VALUE_INK_CY  236     // middle of the digits
#define NAME_Y        92      // name's top edge with no icon above it
#define NAME_Y_ICON   104     // ... and with one
#define ICON_TOP_CY   64      // icon centres (icons are about 70 px square)
#define ICON_BOT_CY   404

typedef struct {
    lv_obj_t* bg;
    lv_obj_t* name;
    lv_obj_t* value;
    lv_obj_t* unit;
    lv_obj_t* icon;
    int font_idx;            // font chosen in settings (0-4)
    bool is_bin_icon;
    lv_color_t colour;
} NumberScreen;

static NumberScreen ns[NUM_SCREENS];

static const lv_font_t* const value_fonts[5] = { &inter_48, &inter_72, &inter_96, &inter_120, &inter_144 };

static lv_obj_t* screen_obj(int n) {
    switch (n) {
        case 0: return ui_Screen1;  case 1: return ui_Screen2;
        case 2: return ui_Screen3;  case 3: return ui_Screen4;
        case 4: return ui_Screen5;  default: return NULL;
    }
}

static lv_color_t parse_colour(const char* hex, lv_color_t fallback) {
    unsigned int r, g, b;
    if (hex && hex[0] == '#' && sscanf(hex, "#%02x%02x%02x", &r, &g, &b) == 3)
        return lv_color_make((uint8_t)r, (uint8_t)g, (uint8_t)b);
    return fallback;
}

static void set_if_changed(lv_obj_t* l, const char* t) {
    if (l && strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}

static lv_obj_t* make_label(lv_obj_t* parent, const lv_font_t* f, lv_color_t c, const char* t) {
    lv_obj_t* l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_label_set_text(l, t);
    return l;
}

void round_number_create(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;
    round_number_destroy(n);
    lv_obj_t* scr = screen_obj(n);
    if (!scr) return;
    NumberScreen& s = ns[n];
    const ScreenConfig& cfg = screen_configs[n];
    // 96pt is the smallest worth using on a screen with nothing else on it
    s.font_idx = cfg.gauge_num_center_font_size;
    if (s.font_idx < MIN_FONT_IDX || s.font_idx > 4) s.font_idx = MIN_FONT_IDX;
    // White unless a colour has been picked (black would be invisible here)
    s.colour = parse_colour(cfg.gauge_num_center_font_color, lv_color_white());
    if (lv_color_to32(s.colour) == lv_color_to32(lv_color_black())) s.colour = lv_color_white();

    // Opaque layer over the gauge (its background, needles and icons)
    s.bg = lv_obj_create(scr);
    lv_obj_remove_style_all(s.bg);
    lv_obj_set_size(s.bg, 480, 480);
    lv_obj_set_pos(s.bg, 0, 0);
    lv_obj_set_style_bg_color(s.bg, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s.bg, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s.bg, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);

    // Name across the top, cut short with "..." if it's too long
    s.name = make_label(s.bg, &inter_bold_32, s.colour, "");
    lv_obj_set_width(s.name, 320);
    lv_label_set_long_mode(s.name, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(s.name, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s.name, 80, NAME_Y);

    // Icon: the top gauge's, at the top or the bottom
    const char* ip = cfg.icon_paths[0];
    if (ip && ip[0]) {
        bool bottom = cfg.icon_pos[0] == 2;
        s.icon = lv_img_create(s.bg);
        lv_img_set_src(s.icon, ip);
        lv_obj_set_align(s.icon, LV_ALIGN_CENTER);
        lv_obj_set_pos(s.icon, 0, (bottom ? ICON_BOT_CY : ICON_TOP_CY) - 240);
        lv_obj_clear_flag(s.icon, LV_OBJ_FLAG_CLICKABLE);
        // Tint is set in round_number_update (zone colour, else the value colour)
        const char* ext = strrchr(ip, '.');
        s.is_bin_icon = ext && strcasecmp(ext, ".bin") == 0;
        if (!bottom) lv_obj_set_y(s.name, NAME_Y_ICON);
    }

    s.value = make_label(s.bg, value_fonts[s.font_idx], s.colour, "--");
    s.unit  = make_label(s.bg, &inter_48, s.colour, "");
    lv_obj_add_flag(s.unit, LV_OBJ_FLAG_HIDDEN);
}

void round_number_destroy(int n) {
    if (n < 0 || n >= NUM_SCREENS) return;
    if (ns[n].bg) lv_obj_del(ns[n].bg);
    memset(&ns[n], 0, sizeof(ns[n]));
}

// Largest font, up to the one chosen, that fits the reading across the circle
static const lv_font_t* fit_font(const char* txt, int max_idx) {
    for (int i = max_idx; i > MIN_FONT_IDX; i--) {
        lv_point_t sz;
        lv_txt_get_size(&sz, txt, value_fonts[i], 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        if (sz.x <= VALUE_MAX_W) return value_fonts[i];
    }
    return value_fonts[MIN_FONT_IDX];
}

// Place the reading with its digits centred on VALUE_INK_CY, unit underneath
static void layout(NumberScreen& s) {
    const lv_font_t* f = lv_obj_get_style_text_font(s.value, 0);
    lv_obj_update_layout(s.value);
    // Digit ink from the font's own "0": its height and how far above the
    // baseline it sits. The baseline is base_line px above the label's bottom.
    lv_font_glyph_dsc_t g;
    int digit_h = lv_font_get_glyph_dsc(f, &g, '0', 0) ? (g.box_h + g.ofs_y) : (int)(f->line_height * 0.6f);
    int baseline_from_top = f->line_height - f->base_line;
    int y = VALUE_INK_CY + digit_h / 2 - baseline_from_top;
    lv_obj_set_pos(s.value, 240 - lv_obj_get_width(s.value) / 2, y);
    if (!lv_obj_has_flag(s.unit, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_update_layout(s.unit);
        lv_obj_set_pos(s.unit, 240 - lv_obj_get_width(s.unit) / 2, VALUE_INK_CY + digit_h / 2 + 18);
    }
}

// Zone (1-4) of the top gauge's alarm zones that holds the value, the
// narrowest if they overlap, as for the gauges; 0 if none
int round_number_zone(int n, float v) {
    if (n < 0 || n >= NUM_SCREENS || isnan(v)) return 0;
    const ScreenConfig& c = screen_configs[n];
    int zone = 0;
    float best = 1e30f;
    for (int z = 1; z <= 4; ++z) {
        float mn = c.min[0][z], mx = c.max[0][z];
        if (mn == mx) continue;
        if (v >= mn && v <= mx && (mx - mn) < best) { best = mx - mn; zone = z; }
    }
    return zone;
}

// Icons are always tinted here (many are drawn in black, which wouldn't
// show on this black screen); white tints them white
static void set_icon_tint(NumberScreen& s, lv_color_t c) {
    bool tint = !s.is_bin_icon;
    lv_opa_t opa = tint ? LV_OPA_COVER : LV_OPA_TRANSP;
    if (lv_obj_get_style_img_recolor_opa(s.icon, 0) != opa)
        lv_obj_set_style_img_recolor_opa(s.icon, opa, 0);
    if (tint && lv_color_to32(lv_obj_get_style_img_recolor(s.icon, 0)) != lv_color_to32(c))
        lv_obj_set_style_img_recolor(s.icon, c, 0);
}

void round_number_update(int n) {
    if (n < 0 || n >= NUM_SCREENS || !ns[n].bg) return;
    NumberScreen& s = ns[n];
    String path = String(screen_configs[n].gauge_num_center_path);

    char vbuf[64];
    char ubuf[24] = "";

    String text;
    bool is_text = get_live_text_by_path(path, text);
    float raw = (path.length() && !is_text) ? get_live_value_by_path(path) : NAN;

    // Alarm zone: its colour (if one is set) for the icon; otherwise the
    // icon matches the reading
    const ScreenConfig& cfg = screen_configs[n];
    int zone = round_number_zone(n, raw);
    lv_color_t icol = s.colour;
    if (zone) {
        lv_color_t zc = parse_colour(cfg.color[0][zone], lv_color_black());
        if (lv_color_to32(zc) != lv_color_to32(lv_color_black())) icol = zc;
    }
    lv_color_t ucol = s.colour;
    String name = path.length() ? get_sensor_description_by_path(path) : String("");
    if (path.length() && name.length() == 0) {
        int dot = path.lastIndexOf('.');
        name = dot >= 0 ? path.substring(dot + 1) : path;
    }

    if (is_text) {
        // Text: as sent, "--" once it's stale; no unit
        snprintf(vbuf, sizeof(vbuf), "%s", text.length() ? text.c_str() : "--");
    } else if (path.startsWith("environment.wind.angle")) {
        // Wind angle: "45°" with the side as the unit, red P / green S
        if (isnan(raw)) {
            strcpy(vbuf, "--");
        } else {
            float a = raw * 180.0f / (float)M_PI;
            a = fmodf(a, 360.0f); if (a > 180.0f) a -= 360.0f; if (a <= -180.0f) a += 360.0f;
            int v = (int)lroundf(fabsf(a));
            snprintf(vbuf, sizeof(vbuf), "%d\xc2\xb0", v);
            if (v != 0 && v != 180) {
                strcpy(ubuf, a > 0 ? "S" : "P");
                ucol = a > 0 ? COL_STBD : COL_PORT;
            }
        }
    } else {
        String unit;
        float v = NAN;
        if (!isnan(raw)) v = convert_unit(raw, get_sensor_unit_by_path(path), path, unit);
        else             convert_unit(0.0f, get_sensor_unit_by_path(path), path, unit);
        format_reading(vbuf, sizeof(vbuf), v, unit.c_str());
        strncpy(ubuf, unit.c_str(), sizeof(ubuf) - 1);
    }

    set_if_changed(s.name, name.c_str());

    bool relayout = false;
    if (strcmp(lv_label_get_text(s.value), vbuf) != 0) {
        const lv_font_t* f = fit_font(vbuf, s.font_idx);
        if (lv_obj_get_style_text_font(s.value, 0) != f) lv_obj_set_style_text_font(s.value, f, 0);
        lv_label_set_text(s.value, vbuf);
        // Too wide even at the smallest size (long text): cut short with "..."
        lv_point_t sz;
        lv_txt_get_size(&sz, vbuf, f, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        if (sz.x > VALUE_MAX_W) {
            lv_label_set_long_mode(s.value, LV_LABEL_LONG_DOT);
            lv_obj_set_size(s.value, VALUE_MAX_W, lv_font_get_line_height(f));   // one line
            lv_obj_set_style_text_align(s.value, LV_TEXT_ALIGN_CENTER, 0);
        } else if (lv_obj_get_style_width(s.value, 0) != LV_SIZE_CONTENT) {
            lv_obj_set_size(s.value, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
            lv_label_set_long_mode(s.value, LV_LABEL_LONG_WRAP);
        }
        relayout = true;
    }
    bool show_unit = ubuf[0] != '\0';
    if (show_unit == lv_obj_has_flag(s.unit, LV_OBJ_FLAG_HIDDEN)) {
        if (show_unit) lv_obj_clear_flag(s.unit, LV_OBJ_FLAG_HIDDEN);
        else           lv_obj_add_flag(s.unit, LV_OBJ_FLAG_HIDDEN);
        relayout = true;
    }
    if (strcmp(lv_label_get_text(s.unit), ubuf) != 0) {
        lv_label_set_text(s.unit, ubuf);
        relayout = true;
    }
    if (s.icon) {
        set_icon_tint(s, icol);
        bool hide = zone && cfg.transparent[0][zone];
        if (hide != lv_obj_has_flag(s.icon, LV_OBJ_FLAG_HIDDEN)) {
            if (hide) lv_obj_add_flag(s.icon, LV_OBJ_FLAG_HIDDEN);
            else      lv_obj_clear_flag(s.icon, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (lv_color_to32(lv_obj_get_style_text_color(s.unit, 0)) != lv_color_to32(ucol))
        lv_obj_set_style_text_color(s.unit, ucol, 0);
    if (relayout) layout(s);
}
