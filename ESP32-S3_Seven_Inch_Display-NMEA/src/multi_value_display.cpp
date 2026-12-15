// multi_value_display.cpp — Quad / Hex / Octo value screens (see the header).
#include "psram_alloc.h"
#include "multi_value_display.h"
#include "screen_config_c_api.h"
#include "unit_convert.h"
#include "ui.h"
#include "value_label.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

// ── Layout ───────────────────────────────────────────────────────────────
// Two rows of cells across the whole screen. Inside a cell, the margins are
// those of a quadrant of the original 480x480 Quad screen (a 240x240 cell).
#define ROWS        2
#define CELL_H      (UI_SCR_H / ROWS)      // 240
#define DESC_X      5
#define DESC_Y      5
#define DESC_H      24
#define VAL_X       10                      // value box: VAL_X .. cell_w - VAL_X
#define UNIT_W      100
#define UNIT_INSET  5                       // unit's right edge from the cell's
#define UNIT_Y      210

typedef struct {
    lv_obj_t* val;
    lv_obj_t* unit;
    lv_obj_t* desc;
    const lv_font_t* font;   // font chosen in the settings
    char text[64];           // as last shown, to skip unchanged updates
    char unit_text[32];
    char desc_text[128];
} Cell;

typedef struct {
    lv_obj_t* root;          // full-screen container; deleting it deletes the cells
    int count;               // 4, 6 or 8; 0 = not built
    Cell cell[MULTI_MAX_SLOTS];
} MultiScreen;

// In PSRAM (see psram_alloc.h): ~1.8 KB per screen
static MultiScreen* m = psram_array<MultiScreen>(NUM_SCREENS);

// Font size setting → font. Sizes run Small (48) .. XX-Large (144).
static const lv_font_t* font_for_size(uint8_t size) {
    switch (size) {
        case 1:  return &inter_72;
        case 2:  return &inter_96;
        case 3:  return &inter_120;
        case 4:  return &inter_144;
        default: return &inter_48;
    }
}

static lv_color_t parse_hex_color(const char* hex, lv_color_t fallback) {
    unsigned int r, g, b;
    if (hex && hex[0] == '#' && sscanf(hex, "#%02x%02x%02x", &r, &g, &b) == 3)
        return lv_color_make((uint8_t)r, (uint8_t)g, (uint8_t)b);
    return fallback;
}

static inline int cell_w(int count) { return UI_SCR_W / (count / ROWS); }

// Top-left of slot k's cell
static void cell_origin(int count, int k, lv_coord_t* x, lv_coord_t* y) {
    int cols = count / ROWS;
    *x = (lv_coord_t)((k % cols) * cell_w(count));
    *y = (lv_coord_t)((k / cols) * CELL_H);
}

// Value label centred in the cell's height (below the description), so a
// smaller font for a long text value stays where the number would be.
static void place_value(int count, int k, lv_obj_t* val, const lv_font_t* f) {
    lv_coord_t x, y;
    cell_origin(count, k, &x, &y);
    lv_coord_t vy = (CELL_H - f->line_height) / 2 + DESC_Y + DESC_H / 2;
    if (vy + f->line_height > CELL_H) vy = CELL_H - f->line_height;
    lv_obj_set_pos(val, x + VAL_X, y + vy);
}

extern "C" int multi_value_count(int display_type) {
    switch (display_type) {
        case DISPLAY_TYPE_QUAD: return 4;
        case DISPLAY_TYPE_HEX:  return 6;
        case DISPLAY_TYPE_OCTO: return 8;
        default:                return 0;
    }
}

extern "C" void multi_value_display_destroy(int s) {
    if (s < 0 || s >= NUM_SCREENS) return;
    if (m[s].root) lv_obj_del(m[s].root);
    memset(&m[s], 0, sizeof(m[s]));
}

extern "C" void multi_value_display_create(int s, int count) {
    if (s < 0 || s >= NUM_SCREENS) return;
    if (count != 4 && count != 6 && count != 8) return;
    multi_value_display_destroy(s);
    lv_obj_t* scr = ui_screen_obj(s);
    if (!scr) return;

    ScreenConfig* cfg = &screen_configs[s];
    // Custom colour, or transparent so the screen's background image shows
    bool custom_bg = strcmp(cfg->background_path, "Custom Color") == 0;

    lv_obj_t* root = lv_obj_create(scr);
    lv_obj_remove_style_all(root);
    lv_obj_set_size(root, UI_SCR_W, UI_SCR_H);
    lv_obj_set_pos(root, 0, 0);
    lv_obj_set_style_bg_color(root, parse_hex_color(cfg->number_bg_color, lv_color_black()), 0);
    lv_obj_set_style_bg_opa(root, custom_bg ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(root, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);   // swipes go through
    m[s].root = root;
    m[s].count = count;

    const int w = cell_w(count);
    for (int k = 0; k < count; k++) {
        Cell& c = m[s].cell[k];
        lv_coord_t x, y;
        cell_origin(count, k, &x, &y);
        const char* hex = multi_slot_font_color(cfg, k);
        lv_color_t col = parse_hex_color(hex, lv_color_white());
        uint8_t* fs = multi_slot_font_size(cfg, k);
        c.font = font_for_size(fs ? *fs : 0);

        c.desc = lv_label_create(root);
        lv_label_set_text(c.desc, "");
        lv_obj_set_size(c.desc, w - 2 * DESC_X, DESC_H);
        lv_label_set_long_mode(c.desc, LV_LABEL_LONG_CLIP);
        lv_obj_set_style_text_font(c.desc, &inter_16, 0);
        lv_obj_set_style_text_color(c.desc, col, 0);
        lv_obj_set_pos(c.desc, x + DESC_X, y + DESC_Y);

        c.val = lv_label_create(root);
        lv_label_set_text(c.val, "---");
        lv_obj_set_size(c.val, w - 2 * VAL_X, LV_SIZE_CONTENT);
        lv_label_set_long_mode(c.val, LV_LABEL_LONG_CLIP);
        lv_obj_set_style_text_align(c.val, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(c.val, c.font, 0);
        lv_obj_set_style_text_color(c.val, col, 0);
        place_value(count, k, c.val, c.font);

        c.unit = lv_label_create(root);
        lv_label_set_text(c.unit, "");
        lv_obj_set_size(c.unit, UNIT_W, DESC_H);
        lv_label_set_long_mode(c.unit, LV_LABEL_LONG_CLIP);
        lv_obj_set_style_text_align(c.unit, LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_style_text_font(c.unit, &inter_16, 0);
        lv_obj_set_style_text_color(c.unit, col, 0);
        lv_obj_set_pos(c.unit, x + w - UNIT_INSET - UNIT_W, y + UNIT_Y);
    }
}

static void apply(int s, int k, const char* text, const char* unit, const char* desc) {
    if (s < 0 || s >= NUM_SCREENS || k < 0 || k >= m[s].count) return;
    Cell& c = m[s].cell[k];
    if (!c.val) return;
    if (!unit) unit = "";
    if (!desc) desc = "";
    if (strcmp(text, c.text) != 0) {
        // Numbers and text both drop to a smaller font only if the chosen one
        // doesn't fit the cell (narrow on Octo screens)
        const lv_font_t* f = set_value_label(c.val, text, true, c.font, cell_w(m[s].count) - 2 * VAL_X);
        place_value(m[s].count, k, c.val, f);
        strncpy(c.text, text, sizeof(c.text) - 1);
        c.text[sizeof(c.text) - 1] = '\0';
    }
    if (strcmp(unit, c.unit_text) != 0) {
        lv_label_set_text(c.unit, unit);
        strncpy(c.unit_text, unit, sizeof(c.unit_text) - 1);
        c.unit_text[sizeof(c.unit_text) - 1] = '\0';
    }
    if (strcmp(desc, c.desc_text) != 0) {
        lv_label_set_text(c.desc, desc);
        strncpy(c.desc_text, desc, sizeof(c.desc_text) - 1);
        c.desc_text[sizeof(c.desc_text) - 1] = '\0';
    }
}

extern "C" void multi_value_display_update(int s, int k, float value,
                                           const char* unit, const char* description) {
    char buf[64];
    if (s < 0 || s >= NUM_SCREENS) return;
    format_value_text(buf, sizeof(buf), value, unit, description,
                      screen_value_decimals(&screen_configs[s], k));
    apply(s, k, buf, unit, description);
}

extern "C" void multi_value_display_update_text(int s, int k, const char* text,
                                                const char* unit, const char* description) {
    apply(s, k, text ? text : "--", unit, description);
}
