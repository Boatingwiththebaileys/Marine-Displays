// Fixed-width text: one label per character in a row, so digits (which
// differ in width in proportional fonts) don't make the text shift as the
// value changes. Every digit gets the width of the widest digit, and N/S/E/W
// the width of the widest of those; other characters use their own width.
#pragma once
#include <lvgl.h>
#include <stdint.h>
#include <string.h>

#define FIXED_TEXT_MAX 20

struct FixedText {
    lv_obj_t* row;
    lv_obj_t* cell[FIXED_TEXT_MAX];
    uint32_t  ch[FIXED_TEXT_MAX];   // character shown in each cell (0 = hidden)
    const lv_font_t* font;
    lv_coord_t digit_w, hem_w;
};

static inline lv_coord_t fixed_text_max_w(const lv_font_t* f, const char* set) {
    lv_coord_t w = 0;
    for (const char* p = set; *p; p++) {
        lv_coord_t g = (lv_coord_t)lv_font_get_glyph_width(f, (uint8_t)*p, 0);
        if (g > w) w = g;
    }
    return w;
}

static inline lv_coord_t fixed_text_char_w(const FixedText& t, uint32_t c) {
    if (c >= '0' && c <= '9') return t.digit_w;
    if (c == 'N' || c == 'S' || c == 'E' || c == 'W') return t.hem_w;
    return (lv_coord_t)lv_font_get_glyph_width(t.font, c, 0);
}

// Create the row (size fits its content; position it with lv_obj_align).
// Children added to t.row after this appear to the right of the text.
static inline void fixed_text_create(FixedText& t, lv_obj_t* parent,
                                     const lv_font_t* font, lv_color_t color) {
    memset(&t, 0, sizeof(t));
    t.font    = font;
    t.digit_w = fixed_text_max_w(font, "0123456789");
    t.hem_w   = fixed_text_max_w(font, "NSEW");
    t.row = lv_obj_create(parent);
    lv_obj_remove_style_all(t.row);
    lv_obj_set_size(t.row, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(t.row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(t.row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    lv_obj_clear_flag(t.row, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    for (int i = 0; i < FIXED_TEXT_MAX; i++) {
        lv_obj_t* c = lv_label_create(t.row);
        lv_obj_set_style_text_font(c, font, 0);
        lv_obj_set_style_text_color(c, color, 0);
        lv_obj_set_style_text_align(c, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(c, "");
        lv_obj_add_flag(c, LV_OBJ_FLAG_HIDDEN);
        t.cell[i] = c;
    }
}

// Show UTF-8 text, changing only the cells whose character changed.
static inline void fixed_text_set(FixedText& t, const char* s) {
    if (!t.row) return;
    int i = 0;
    uint32_t pos = 0;
    while (s && s[pos] && i < FIXED_TEXT_MAX) {
        uint32_t start = pos;
        uint32_t c = _lv_txt_encoded_next(s, &pos);
        if (t.ch[i] != c) {
            char buf[8] = {0};
            uint32_t len = pos - start;
            if (len > sizeof(buf) - 1) len = sizeof(buf) - 1;
            memcpy(buf, s + start, len);
            lv_label_set_text(t.cell[i], buf);
            lv_obj_set_width(t.cell[i], fixed_text_char_w(t, c));
            if (t.ch[i] == 0) lv_obj_clear_flag(t.cell[i], LV_OBJ_FLAG_HIDDEN);
            t.ch[i] = c;
        }
        i++;
    }
    for (; i < FIXED_TEXT_MAX; i++) {
        if (t.ch[i] != 0) {
            lv_obj_add_flag(t.cell[i], LV_OBJ_FLAG_HIDDEN);
            t.ch[i] = 0;
        }
    }
}
