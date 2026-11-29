// screen_config_c_api.h - C-friendly API for ScreenConfig
#ifndef SCREEN_CONFIG_C_API_H
#define SCREEN_CONFIG_C_API_H

#include "calibration_types.h" // For GaugeCalibrationPoint
#include <stdint.h>
#include <stddef.h>   // offsetof

// Avoid including C++-heavy headers here (UI C files include this header).
// If `NUM_SCREENS` is not defined by the build, default to 5.
#ifndef NUM_SCREENS
#define NUM_SCREENS 5
#endif

#ifdef __cplusplus
extern "C" {
#endif

// Display type enumeration
typedef enum {
	DISPLAY_TYPE_GAUGE = 0,       // Traditional gauge with needles
	DISPLAY_TYPE_NUMBER = 1,      // Full screen number display
	DISPLAY_TYPE_DUAL = 2,        // Dual number display (top and bottom)
	DISPLAY_TYPE_QUAD = 3,        // Quad number display (4 quadrants)
	DISPLAY_TYPE_GAUGE_NUMBER = 4,// Gauge (top) + Number (center)
        DISPLAY_TYPE_GRAPH = 5,       // LVGL chart/graph display
        DISPLAY_TYPE_COMPASS = 6,     // Rotating compass display (heading)
        DISPLAY_TYPE_POSITION = 7,    // Lat/Lon + UTC time display
        DISPLAY_TYPE_AIS = 8,         // AIS radar display
        DISPLAY_TYPE_ATTITUDE = 9,    // Attitude (pitch/roll) indicator
        DISPLAY_TYPE_ANCHOR = 10,     // Anchor alarm with map view
        DISPLAY_TYPE_WIND = 11,       // Wind: apparent/true wind and drift
        DISPLAY_TYPE_HEX = 12,        // Six values (3 x 2), full panel width
        DISPLAY_TYPE_OCTO = 13,       // Eight values (4 x 2), full panel width
        DISPLAY_TYPE_NONE = 14,       // Screen switched off: skipped when swiping
        DISPLAY_TYPE_NAV = 15,        // Navigation: attitude indicator, side tapes, heading tape
        DISPLAY_TYPE_DIAL = 16,       // Dial: a drawn gauge (scale, sectors, needle, value, peaks)
        DISPLAY_TYPE_DIAL2 = 17       // Two dials side by side
} DisplayType;
#define DISPLAY_TYPE_COUNT 18
#define IS_DIAL_TYPE(t) ((t) == DISPLAY_TYPE_DIAL || (t) == DISPLAY_TYPE_DIAL2)

// ── Dial gauge (DISPLAY_TYPE_DIAL) ───────────────────────────────────────
// Dial 1 (the only one, or the left one) is number_path, with value slot 0's
// label and decimals; dial 2 (right) is dial2_path, with slot 1's.
#define DIAL_SECTORS     4
#define DIAL_MAGIC       0xD1         // DialConfig::magic once it has been set up
#define DIAL_ANGLE_AUTO  (-32768)     // ang_zero: none (the scale is even from min to max)
enum {
	DIAL_OPT_VALUE      = 0x01,       // value in the middle
	DIAL_OPT_UNIT       = 0x02,       // its unit under it
	DIAL_OPT_PEAK_MARKS = 0x04,       // markers at the highest / lowest
	DIAL_OPT_PEAK_TEXT  = 0x08,       // and their values at the side, with a Reset button
	DIAL_OPT_SECTOR_COL = 0x10,       // value text in the colour of the sector it's in
	DIAL_OPT_NUMBERS    = 0x20,       // numbers on the scale
	DIAL_OPT_LABEL      = 0x40,       // the field's name, top left
};
enum { DIAL_PEAK_HOLD = 0, DIAL_PEAK_10S, DIAL_PEAK_1M, DIAL_PEAK_5M, DIAL_PEAK_15M, DIAL_PEAK_1H,
       DIAL_PEAK_COUNT };
typedef struct __attribute__((packed)) {
	float from, to;
	char color[8];                    // #RRGGBB
} DialSector;
typedef struct __attribute__((packed)) {
	uint8_t magic;                    // DIAL_MAGIC; anything else = not set up yet (defaults)
	float min, max;                   // the scale
	int16_t ang_min, ang_max;         // needle angle at min / max: degrees, 0 = up, clockwise +
	int16_t ang_zero;                 // needle angle at 0 (if 0 is on the scale), else DIAL_ANGLE_AUTO
	float major;                      // step between numbered ticks; 0 = automatic
	uint8_t minor;                    // small ticks between them (0-9)
	int8_t scale_dp;                  // decimals of the scale's numbers; -1 = automatic
	uint8_t opts;                     // DIAL_OPT_*
	uint8_t value_size;               // 0 Medium, 1 Large, 2 X-Large
	uint8_t hub_size;                 // 0 Small, 1 Medium, 2 Large (the disc with the value)
	uint8_t peak_window;              // unused (the highest / lowest are since Reset); kept for the layout
	uint8_t smoothing;                // needle: 0 off, 1 light, 2 heavy
	uint8_t face_opa;                 // face, 0-100 %
	uint8_t sector_on;                // bit k: sector k shown
	uint8_t sector_buz;               // bit k: the buzzer sounds while the value is in sector k
	char bg_color[8], face_color[8], bezel_color[8], track_color[8];
	char tick_color[8], needle_color[8], value_color[8], hub_color[8];
	DialSector sector[DIAL_SECTORS];
} DialConfig;

// Data fields on the Navigation screen (index into nav_path / nav_color, and
// the custom label slot)
enum {
	NAV_LEFT_TAPE = 0,       // left tape (default SOG)
	NAV_RIGHT_TAPE,          // right tape (default depth)
	NAV_HEADING,             // heading tape across the bottom (default heading)
	NAV_LEFT_TOP,            // small readouts above and below the tapes
	NAV_LEFT_BOTTOM,
	NAV_RIGHT_TOP,
	NAV_RIGHT_BOTTOM,
	NAV_BASE_FIELDS,         // fields above are in nav_path / nav_color
	NAV_ADI_TL = NAV_BASE_FIELDS,   // overlays in the attitude indicator's corners
	NAV_ADI_TR,                     // (nav_corner_path / nav_corner_color)
	NAV_ADI_BL,
	NAV_ADI_BR,
	NAV_FIELD_COUNT
};

// Value slots on the Quad / Hex / Octo screens. Slots 0-3 are the quad_tl/tr/
// bl/br fields (so a Quad screen keeps its settings when changed to Hex or
// Octo); slots 4-7 are the multi_* fields at the end of ScreenConfig.
#define MULTI_MAX_SLOTS 8
#define MULTI_EXTRA_SLOTS 4

// Value slots with their own decimals setting (value_decimals), the most any
// screen type has; and the most decimals that can be chosen.
#define VALUE_SLOTS 12            // value_decimals (0-7) + value_decimals_ext (8-11)
#define VALUE_SLOTS_BASE 8
#define VALUE_DECIMALS_MAX 4

// Data source slots (src_path), the most any screen type uses (Wind: 12)
#define SRC_SLOTS 12

// Number display background type (uses bg_image field)
// bg_image = "" or "Default" -> transparent/default background
// bg_image = "/path/to/file.bin" -> bin file background
// bg_image = "Custom Color" -> use number_bg_color field

// Number display font size
typedef enum {
	NUMBER_FONT_SMALL = 0,     // 48pt (1x)
	NUMBER_FONT_MEDIUM = 1,    // 72pt (1.5x scale)
	NUMBER_FONT_LARGE = 2,     // 96pt (2x scale)
	NUMBER_FONT_XLARGE = 3,    // 120pt (2.5x scale)
	NUMBER_FONT_XXLARGE = 4    // 144pt (3x scale)
} NumberFontSize;

// Graph time range options
typedef enum {
	GRAPH_TIME_10S = 0,        // 10 seconds
	GRAPH_TIME_30S = 1,        // 30 seconds
	GRAPH_TIME_1M = 2,         // 1 minute
	GRAPH_TIME_5M = 3,         // 5 minutes
	GRAPH_TIME_10M = 4,        // 10 minutes
	GRAPH_TIME_30M = 5         // 30 minutes
} GraphTimeRange;

// Graph chart type
typedef enum {
	GRAPH_CHART_LINE = 0,      // Line chart
	GRAPH_CHART_BAR = 1,       // Bar/column chart
	GRAPH_CHART_SCATTER = 2    // Scatter plot
} GraphChartType;

typedef struct {
	GaugeCalibrationPoint cal[2][5]; // 2 gauges, 5 points each
	char icon_paths[2][128];         // 2 icons (top/bottom)
	uint8_t show_bottom;             // 1 = show bottom gauge/icon, 0 = hide (single gauge mode)
	char background_path[128];      // optional per-screen background image path
	uint8_t icon_pos[2];            // icon position per icon: 0=top,1=right,2=bottom,3=left
	float min[2][5];                 // min for each zone
	float max[2][5];                 // max for each zone
	char color[2][5][8];             // color hex for each zone
	int transparent[2][5];           // transparency for each zone
	int buzzer[2][5];                // buzzer enabled for each zone
	uint8_t display_type;            // DisplayType: 0=Gauge, 1=Number, 2=Dual
	// Number display settings (background uses background_path: empty/"Default"=default, bin path=file, "Custom Color"=use color)
	char number_bg_color[8];         // Hex color (e.g., "#FF0000") when background_path is "Custom Color"
	uint8_t number_font_size;        // NumberFontSize
	char number_font_color[8];       // Hex color for number text
	char number_path[128];           // Signal K path for number display
	// Dual display settings (top and bottom number displays)
	char dual_top_path[128];         // Signal K path for top display
	uint8_t dual_top_font_size;      // NumberFontSize for top display
	char dual_top_font_color[8];     // Hex color for top text
	char dual_bottom_path[128];      // Signal K path for bottom display
	uint8_t dual_bottom_font_size;   // NumberFontSize for bottom display
	char dual_bottom_font_color[8];  // Hex color for bottom text
	// Quad display settings (4 quadrant number displays)
	char quad_tl_path[128];          // Signal K path for top-left
	uint8_t quad_tl_font_size;       // NumberFontSize for top-left
	char quad_tl_font_color[8];      // Hex color for top-left
	char quad_tr_path[128];          // Signal K path for top-right
	uint8_t quad_tr_font_size;       // NumberFontSize for top-right
	char quad_tr_font_color[8];      // Hex color for top-right
	char quad_bl_path[128];          // Signal K path for bottom-left
	uint8_t quad_bl_font_size;       // NumberFontSize for bottom-left
	char quad_bl_font_color[8];      // Hex color for bottom-left
	char quad_br_path[128];          // Signal K path for bottom-right
	uint8_t quad_br_font_size;       // NumberFontSize for bottom-right
	char quad_br_font_color[8];      // Hex color for bottom-right
	// Gauge+Number display settings (top gauge + center number)
	char gauge_num_center_path[128]; // Signal K path for center number
	uint8_t gauge_num_center_font_size; // NumberFontSize for center number
	char gauge_num_center_font_color[8]; // Hex color for center number
	uint8_t graph_chart_type;         // GraphChartType for graph display
	uint8_t graph_time_range;         // GraphTimeRange for graph time window
	char graph_path_2[128];           // Signal K path for second graph series
	char graph_color_2[8];            // Hex color for second graph series
	// Position & Time display colours
	char pos_latlon_color[8];         // #RRGGBB for lat/lon value text
	char pos_time_color[8];           // #RRGGBB for time label text
	char pos_divider_color[8];        // #RRGGBB for divider lines
	// ── Added for the Hex / Octo screens ─────────────────────────────────
	// New fields go at the END: configs saved by older firmware are shorter,
	// and the loader copies what's there and leaves these at their defaults
	// (see SCREEN_CONFIG_V1_SIZE).
	char multi_path[MULTI_EXTRA_SLOTS][128];      // value slots 5-8 (index 4-7)
	uint8_t multi_font_size[MULTI_EXTRA_SLOTS];   // NumberFontSize
	char multi_font_color[MULTI_EXTRA_SLOTS][8];  // #RRGGBB
	float multi_low[MULTI_EXTRA_SLOTS];           // low alarm threshold
	float multi_high[MULTI_EXTRA_SLOTS];          // high alarm threshold
	uint8_t multi_low_buz[MULTI_EXTRA_SLOTS];     // 1 = low alarm sounds the buzzer
	uint8_t multi_high_buz[MULTI_EXTRA_SLOTS];    // 1 = high alarm sounds the buzzer
	// ── Added for the Navigation screen ──────────────────────────────────
	char nav_path[NAV_BASE_FIELDS][128];          // N2K field id or Signal K path; "" / "0" = none
	char nav_color[NAV_BASE_FIELDS][8];           // #RRGGBB for the field's value
	float nav_range[2];                           // visible span of the left / right tape; 0 = automatic
	char nav_att_path[2][128];                    // Navigation pitch [0] and roll [1] sources ("" / "0" = none)
	// Decimal places per value slot: 0 = automatic (the field's usual), else
	// decimals + 1. Slots: Single 0; Dual 0 top, 1 bottom; Quad / Hex / Octo
	// 0-7 (see multi_slot_*); Navigation NAV_* fields.
	uint8_t value_decimals[VALUE_SLOTS_BASE];
	// Data sources of the Wind, AIS, Position, Anchor and Attitude screens
	// (slots per type: see screen_sources.h). "" = the default, "0" = none.
	char src_path[SRC_SLOTS][128];
	// ── Added for the Navigation corner fields ───────────────────────────
	char nav_corner_path[4][128];                 // NAV_ADI_TL .. NAV_ADI_BR; "" / "0" = none
	char nav_corner_color[4][8];
	uint8_t value_decimals_ext[VALUE_SLOTS - VALUE_SLOTS_BASE];   // value slots 8-11
	uint8_t nav_corner_size[4];                   // corner fields: 0 Large, 1 Medium, 2 Small
	// ── Added for the Navigation tape graphs ─────────────────────────────
	uint8_t nav_graph_on[2];                      // waterfall graph behind the left / right tape
	uint8_t nav_graph_range[2];                   // its time span: GraphTimeRange
	char nav_graph_color[2][8];                   // its line colour, #RRGGBB ("" = green)
	uint8_t nav_graph_opts[2];                    // NAV_GRAPH_* flags
	// ── Added for the Navigation "+" prefix ──────────────────────────────
	uint16_t nav_plus_sign;                       // bit k (NAV_*): "+" before positive values
	// ── Added for the Navigation ground grid ─────────────────────────────
	uint8_t nav_grid;                             // NAV_GRID_* flags (0 = no grid)
	uint8_t nav_grid_spread;                      // 0-100 %: vanishing point above the horizon
	                                              // (0 = on it), as % of the indicator's height
	uint8_t nav_grid_tile;                        // tile size, % of the standard (25-250; 0 = 100)
	// ── Added for the Dial screen ────────────────────────────────────────
	DialConfig dial;
	// ── Added for the Dual Dial screen: the right-hand dial ──────────────
	char dial2_path[128];
	DialConfig dial2;
	// Add more fields as needed — at the end, and see SCREEN_CONFIG_V1_SIZE
} __attribute__((packed)) ScreenConfig;

// Sizes of a ScreenConfig as saved by older firmware: before the Hex/Octo
// fields (V1), before the Navigation fields (V2), and before the Navigation
// pitch / roll sources (V3). The loader accepts these.
#define SCREEN_CONFIG_V1_SIZE (offsetof(ScreenConfig, multi_path))
#define SCREEN_CONFIG_V2_SIZE (offsetof(ScreenConfig, nav_path))
#define SCREEN_CONFIG_V3_SIZE (offsetof(ScreenConfig, nav_att_path))
#define SCREEN_CONFIG_V4_SIZE (offsetof(ScreenConfig, nav_corner_path))
#define SCREEN_CONFIG_V5_SIZE (offsetof(ScreenConfig, nav_corner_size))
#define SCREEN_CONFIG_V6_SIZE (offsetof(ScreenConfig, nav_graph_on))
#define SCREEN_CONFIG_V7_SIZE (offsetof(ScreenConfig, nav_graph_opts))
#define SCREEN_CONFIG_V8_SIZE (offsetof(ScreenConfig, nav_plus_sign))
#define SCREEN_CONFIG_V9_SIZE (offsetof(ScreenConfig, nav_grid))
#define SCREEN_CONFIG_V10_SIZE (offsetof(ScreenConfig, nav_grid_spread))
#define SCREEN_CONFIG_V11_SIZE (offsetof(ScreenConfig, dial))
#define SCREEN_CONFIG_V12_SIZE (offsetof(ScreenConfig, dial2_path))
static inline int screen_config_known_size(size_t n) {
	return n == sizeof(ScreenConfig) || n == SCREEN_CONFIG_V1_SIZE ||
	       n == SCREEN_CONFIG_V2_SIZE || n == SCREEN_CONFIG_V3_SIZE ||
	       n == SCREEN_CONFIG_V4_SIZE || n == SCREEN_CONFIG_V5_SIZE ||
	       n == SCREEN_CONFIG_V6_SIZE || n == SCREEN_CONFIG_V7_SIZE ||
	       n == SCREEN_CONFIG_V8_SIZE || n == SCREEN_CONFIG_V9_SIZE ||
	       n == SCREEN_CONFIG_V10_SIZE || n == SCREEN_CONFIG_V11_SIZE ||
	       n == SCREEN_CONFIG_V12_SIZE;
}

// Dial: a good-looking first setup (keeps nothing; see dial_config_defaults_range)
static inline void dial_cfg_color(char* dst, const char* hex) {
	int i = 0;
	for (; i < 7 && hex[i]; i++) dst[i] = hex[i];
	dst[i] = '\0';
}
static inline void dial_config_defaults_range(DialConfig* d, float lo, float hi) {
	static const char* const sec_col[DIAL_SECTORS] = {"#F5C400", "#E5322D", "#2EA043", "#2F81F7"};
	if (!(hi > lo)) { lo = 0.0f; hi = 100.0f; }
	const float span = hi - lo;
	d->magic = DIAL_MAGIC;
	d->min = lo; d->max = hi;
	d->ang_min = -135; d->ang_max = 135; d->ang_zero = DIAL_ANGLE_AUTO;
	d->major = 0.0f; d->minor = 4; d->scale_dp = -1;
	d->opts = DIAL_OPT_VALUE | DIAL_OPT_UNIT | DIAL_OPT_PEAK_MARKS | DIAL_OPT_PEAK_TEXT |
	          DIAL_OPT_NUMBERS | DIAL_OPT_LABEL;
	d->value_size = 1; d->hub_size = 1;
	d->peak_window = DIAL_PEAK_1M; d->smoothing = 1; d->face_opa = 100;
	dial_cfg_color(d->bg_color, "#000000");
	dial_cfg_color(d->face_color, "#16202C");
	dial_cfg_color(d->bezel_color, "#9AA0A6");
	dial_cfg_color(d->track_color, "#3C434B");
	dial_cfg_color(d->tick_color, "#FFFFFF");
	dial_cfg_color(d->needle_color, "#FFFFFF");
	dial_cfg_color(d->value_color, "#FFFFFF");
	dial_cfg_color(d->hub_color, "#000000");
	// Caution and danger at the top of the range; two spare sectors, off
	d->sector_on = 0x03;
	d->sector_buz = 0;
	d->sector[0].from = lo + 0.70f * span; d->sector[0].to = lo + 0.85f * span;
	d->sector[1].from = lo + 0.85f * span; d->sector[1].to = hi;
	d->sector[2].from = lo; d->sector[2].to = lo + 0.15f * span;
	d->sector[3].from = lo + 0.40f * span; d->sector[3].to = lo + 0.60f * span;
	for (int k = 0; k < DIAL_SECTORS; k++) dial_cfg_color(d->sector[k].color, sec_col[k]);
}
static inline void dial_config_defaults(DialConfig* d) { dial_config_defaults_range(d, 0.0f, 100.0f); }

// Dial u of a screen (0 = the only / left one, 1 = right) and its data field
static inline DialConfig* dial_cfg(ScreenConfig* c, int u) { return u ? &c->dial2 : &c->dial; }
static inline char* dial_path(ScreenConfig* c, int u) { return u ? c->dial2_path : c->number_path; }
static inline int dial_count(int display_type) {
	return display_type == DISPLAY_TYPE_DIAL2 ? 2 : display_type == DISPLAY_TYPE_DIAL ? 1 : 0;
}

// The first shown sector with its buzzer on that v is in; -1 = none (or v is NAN)
static inline int dial_alarm_sector(const DialConfig* d, float v) {
	if (d->magic != DIAL_MAGIC || v != v) return -1;
	for (int k = 0; k < DIAL_SECTORS; k++) {
		if (!((d->sector_on & d->sector_buz) & (1 << k))) continue;
		float a = d->sector[k].from < d->sector[k].to ? d->sector[k].from : d->sector[k].to;
		float b = d->sector[k].from < d->sector[k].to ? d->sector[k].to : d->sector[k].from;
		if (v >= a && v <= b) return k;
	}
	return -1;
}

// Navigation ground grid (nav_grid): a perspective grid on the attitude
// indicator's ground
#define NAV_GRID_ON    0x01   // shown
#define NAV_GRID_MOVE  0x02   // slides with the boat's speed and turns with its heading
#define NAV_GRID_SPREAD_DEF  30
static inline int nav_grid_tile_pct(const ScreenConfig* c) {
	int t = c->nav_grid_tile;
	return t == 0 ? 100 : t < 25 ? 25 : t > 250 ? 250 : t;
}
static inline int nav_grid_spread_pct(const ScreenConfig* c) {
	return c->nav_grid_spread > 100 ? 100 : c->nav_grid_spread;
}

// Navigation tape graph options (nav_graph_opts)
#define NAV_GRAPH_CENTRE_LINE   0x01   // grey line midway across the value axis
#define NAV_GRAPH_CURRENT_LINE  0x02   // grey line at the latest reading
// Bits 2-4: the stat shown in place of the bottom axis (NAV_STAT_*). Bit 2
// alone was the old "Show stats" tick box, so that reads as Average.
#define NAV_GRAPH_STAT_SHIFT    2
#define NAV_GRAPH_STAT_MASK     0x1C
enum { NAV_STAT_NONE = 0, NAV_STAT_AVG, NAV_STAT_MEDIAN, NAV_STAT_MIN, NAV_STAT_MAX,
       NAV_STAT_RANGE, NAV_STAT_SD, NAV_STAT_COUNT };
static inline int nav_graph_stat(uint8_t opts) {
	int st = (opts & NAV_GRAPH_STAT_MASK) >> NAV_GRAPH_STAT_SHIFT;
	return st < NAV_STAT_COUNT ? st : NAV_STAT_NONE;
}

// Navigation field k (NAV_*): its path and value colour, wherever they're kept
static inline char* nav_field_path(ScreenConfig* c, int k) {
	if (k >= 0 && k < NAV_BASE_FIELDS) return c->nav_path[k];
	if (k >= NAV_ADI_TL && k < NAV_FIELD_COUNT) return c->nav_corner_path[k - NAV_ADI_TL];
	return NULL;
}
static inline char* nav_field_color(ScreenConfig* c, int k) {
	if (k >= 0 && k < NAV_BASE_FIELDS) return c->nav_color[k];
	if (k >= NAV_ADI_TL && k < NAV_FIELD_COUNT) return c->nav_corner_color[k - NAV_ADI_TL];
	return NULL;
}

// Navigation field k (NAV_*): show "+" before positive values ("+20.0")
static inline int nav_field_plus_sign(const ScreenConfig* c, int k) {
	return c && k >= 0 && k < NAV_FIELD_COUNT && (c->nav_plus_sign & (1u << k)) != 0;
}
static inline void nav_set_field_plus_sign(ScreenConfig* c, int k, int on) {
	if (!c || k < 0 || k >= NAV_FIELD_COUNT) return;
	if (on) c->nav_plus_sign = (uint16_t)(c->nav_plus_sign | (1u << k));
	else    c->nav_plus_sign = (uint16_t)(c->nav_plus_sign & ~(1u << k));
}

// ── Quad / Hex / Octo value slots ───────────────────────────────────────────
// Slot k (0-7): left to right, top row first. Slots 0-3 are the Quad fields
// (TL, TR, BL, BR), 4-7 the multi_* fields. NULL for a slot out of range.
static inline char* multi_slot_path(ScreenConfig* c, int k) {
	switch (k) {
		case 0: return c->quad_tl_path;  case 1: return c->quad_tr_path;
		case 2: return c->quad_bl_path;  case 3: return c->quad_br_path;
	}
	return (k >= 4 && k < MULTI_MAX_SLOTS) ? c->multi_path[k - 4] : NULL;
}
static inline uint8_t* multi_slot_font_size(ScreenConfig* c, int k) {
	switch (k) {
		case 0: return &c->quad_tl_font_size;  case 1: return &c->quad_tr_font_size;
		case 2: return &c->quad_bl_font_size;  case 3: return &c->quad_br_font_size;
	}
	return (k >= 4 && k < MULTI_MAX_SLOTS) ? &c->multi_font_size[k - 4] : NULL;
}
static inline char* multi_slot_font_color(ScreenConfig* c, int k) {
	switch (k) {
		case 0: return c->quad_tl_font_color;  case 1: return c->quad_tr_font_color;
		case 2: return c->quad_bl_font_color;  case 3: return c->quad_br_font_color;
	}
	return (k >= 4 && k < MULTI_MAX_SLOTS) ? c->multi_font_color[k - 4] : NULL;
}
// Alarms. Slots 0-3 keep the gauge zones the Quad screen has always used:
// TL low/high = min[0][1]/max[0][2], TR = [0][3]/[0][4], BL = [1][1]/[1][2],
// BR = [1][3]/[1][4]. Get/set rather than pointers: the struct is packed, and
// an unaligned float/int pointer faults on the ESP32-S3.
#define MULTI_G(k)  ((k) / 2)
#define MULTI_ZL(k) (1 + ((k) % 2) * 2)
#define MULTI_ZH(k) (MULTI_ZL(k) + 1)
static inline float multi_slot_low(const ScreenConfig* c, int k) {
	return k < 4 ? c->min[MULTI_G(k)][MULTI_ZL(k)] : c->multi_low[k - 4];
}
static inline float multi_slot_high(const ScreenConfig* c, int k) {
	return k < 4 ? c->max[MULTI_G(k)][MULTI_ZH(k)] : c->multi_high[k - 4];
}
static inline int multi_slot_low_buz(const ScreenConfig* c, int k) {
	return k < 4 ? c->buzzer[MULTI_G(k)][MULTI_ZL(k)] != 0 : c->multi_low_buz[k - 4] != 0;
}
static inline int multi_slot_high_buz(const ScreenConfig* c, int k) {
	return k < 4 ? c->buzzer[MULTI_G(k)][MULTI_ZH(k)] != 0 : c->multi_high_buz[k - 4] != 0;
}
static inline void multi_slot_set_alarms(ScreenConfig* c, int k, float low, int low_buz,
                                         float high, int high_buz) {
	if (k < 0 || k >= MULTI_MAX_SLOTS) return;
	if (k < 4) {
		c->min[MULTI_G(k)][MULTI_ZL(k)] = low;   c->buzzer[MULTI_G(k)][MULTI_ZL(k)] = low_buz ? 1 : 0;
		c->max[MULTI_G(k)][MULTI_ZH(k)] = high;  c->buzzer[MULTI_G(k)][MULTI_ZH(k)] = high_buz ? 1 : 0;
	} else {
		c->multi_low[k - 4] = low;    c->multi_low_buz[k - 4] = low_buz ? 1 : 0;
		c->multi_high[k - 4] = high;  c->multi_high_buz[k - 4] = high_buz ? 1 : 0;
	}
}

// Decimal places chosen for value slot k, or -1 for automatic
static inline int screen_value_decimals(const ScreenConfig* c, int k) {
	if (!c || k < 0 || k >= VALUE_SLOTS) return -1;
	int v = k < VALUE_SLOTS_BASE ? c->value_decimals[k] : c->value_decimals_ext[k - VALUE_SLOTS_BASE];
	return (v >= 1 && v <= VALUE_DECIMALS_MAX + 1) ? v - 1 : -1;
}
// Store the setting for slot k: 0 = automatic, else decimals + 1
static inline void screen_set_value_decimals(ScreenConfig* c, int k, uint8_t v) {
	if (!c || k < 0 || k >= VALUE_SLOTS) return;
	if (k < VALUE_SLOTS_BASE) c->value_decimals[k] = v;
	else c->value_decimals_ext[k - VALUE_SLOTS_BASE] = v;
}

// Expose the screen_configs array (NUM_SCREENS entries, in PSRAM) to C files
extern ScreenConfig* screen_configs;

#ifdef __cplusplus
}
#endif

#endif // SCREEN_CONFIG_C_API_H
