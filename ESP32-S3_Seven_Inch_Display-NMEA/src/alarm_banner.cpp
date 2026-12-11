#include "alarm_banner.h"
#include "ui.h"
#include <Arduino.h>

static const int      MAX_ALARMS = 8;       // at once; more wait their turn
static const uint32_t TURN_MS    = 3000;    // how long each shows, if there are several
static const lv_coord_t BANNER_H = 84;

struct Alarm { char text[72]; int id; };
static Alarm g_alarms[MAX_ALARMS];
static int g_count = 0;

static lv_obj_t* g_banner = NULL;
static lv_obj_t* g_text = NULL;
static lv_obj_t* g_hint = NULL;
static int g_phase = -1;                    // colours showing, -1 = hidden
static int g_turn = 0;                      // which alarm is showing
static int g_shown_id = -1;
static uint32_t g_turn_ms = 0;              // when it was its turn
static int g_tapped = -1;

void alarm_banner_begin() { g_count = 0; }

void alarm_banner_add(const char* text, int id) {
    if (g_count >= MAX_ALARMS) return;
    snprintf(g_alarms[g_count].text, sizeof(g_alarms[0].text), "%s", text);
    g_alarms[g_count++].id = id;
}

int alarm_banner_tapped() {
    const int t = g_tapped;
    g_tapped = -1;
    return t;
}

static void tap_cb(lv_event_t*) {
    // Not if it has only just changed: the tap was meant for the one before
    if (g_count > 1 && millis() - g_turn_ms < 500) return;
    g_tapped = g_shown_id;
}

static bool create() {
    g_banner = lv_obj_create(lv_layer_top());
    if (!g_banner) return false;
    lv_obj_remove_style_all(g_banner);
    lv_obj_set_size(g_banner, UI_SCR_W, BANNER_H);
    lv_obj_set_pos(g_banner, 0, 0);
    lv_obj_set_style_bg_opa(g_banner, LV_OPA_COVER, 0);
    lv_obj_clear_flag(g_banner, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(g_banner, tap_cb, LV_EVENT_SHORT_CLICKED, NULL);
    g_text = lv_label_create(g_banner);
    lv_label_set_long_mode(g_text, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(g_text, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(g_text, "");
    g_hint = lv_label_create(g_banner);
    lv_obj_set_style_text_font(g_hint, &inter_16, 0);
    lv_label_set_text(g_hint, "tap to dismiss");
    lv_obj_align(g_hint, LV_ALIGN_BOTTOM_MID, 0, -3);
    return true;
}

// One line, in the largest of the three fonts it fits in
static void set_text(const char* text, bool hint) {
    static const lv_font_t* const FONTS[] = {&inter_48, &inter_32, &inter_24};
    const lv_coord_t w = UI_SCR_W - 20;
    const lv_font_t* font = FONTS[2];
    for (const lv_font_t* f : FONTS) {
        if (lv_txt_get_width(text, strlen(text), f, 0, LV_TEXT_FLAG_NONE) > w) continue;
        font = f;
        break;
    }
    lv_obj_set_style_text_font(g_text, font, 0);
    lv_obj_set_size(g_text, w, lv_font_get_line_height(font));
    lv_obj_align(g_text, LV_ALIGN_CENTER, 0, hint ? -8 : 0);
    lv_label_set_text(g_text, text);
}

bool alarm_banner_show() {
    if (g_count == 0) {
        if (g_banner && g_phase >= 0) lv_obj_add_flag(g_banner, LV_OBJ_FLAG_HIDDEN);
        g_phase = -1;
        g_turn = 0;
        g_shown_id = -1;
        return false;
    }
    if (!g_banner && !create()) return false;
    const uint32_t now = millis();
    if (g_phase < 0) g_turn_ms = now;
    if (g_turn >= g_count) { g_turn = 0; g_turn_ms = now; }
    if (g_count > 1 && now - g_turn_ms >= TURN_MS) { g_turn = (g_turn + 1) % g_count; g_turn_ms = now; }

    // Every change here redraws the banner, so only when there is one: the
    // text when it's different, the colours twice a second
    static char shown_text[sizeof(g_alarms[0].text)] = "";
    static bool shown_hint = true;
    const Alarm& a = g_alarms[g_turn];
    const bool hint = a.id >= 0;
    g_shown_id = a.id;
    if (strcmp(shown_text, a.text) != 0 || hint != shown_hint) {
        snprintf(shown_text, sizeof(shown_text), "%s", a.text);
        shown_hint = hint;
        set_text(a.text, hint);
        if (hint) { lv_obj_clear_flag(g_hint, LV_OBJ_FLAG_HIDDEN); lv_obj_add_flag(g_banner, LV_OBJ_FLAG_CLICKABLE); }
        else      { lv_obj_add_flag(g_hint, LV_OBJ_FLAG_HIDDEN);   lv_obj_clear_flag(g_banner, LV_OBJ_FLAG_CLICKABLE); }
    }

    const int phase = (now / 500) % 2;
    if (phase == g_phase) return true;
    const lv_color_t red = lv_color_make(200, 0, 0);
    const lv_color_t fg = phase ? red : lv_color_white();
    lv_obj_set_style_bg_color(g_banner, phase ? lv_color_white() : red, 0);
    lv_obj_set_style_text_color(g_text, fg, 0);
    lv_obj_set_style_text_color(g_hint, fg, 0);
    if (g_phase < 0) {
        lv_obj_clear_flag(g_banner, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(g_banner);
    }
    g_phase = phase;
    return true;
}
