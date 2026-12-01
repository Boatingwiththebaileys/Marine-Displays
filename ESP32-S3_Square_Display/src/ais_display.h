#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "lvgl.h"
#include <stdint.h>

// Maximum number of AIS targets to track and render
#define AIS_MAX_TARGETS 50

// AIS range presets (nautical miles) — stored in ScreenConfig.graph_time_range
// (repurposed for AIS when display_type == DISPLAY_TYPE_AIS)
typedef enum {
    AIS_RANGE_0_5NM = 0,  // 0.5 NM
    AIS_RANGE_1NM   = 1,  // 1 NM
    AIS_RANGE_2NM   = 2,  // 2 NM
    AIS_RANGE_5NM   = 3,  // 5 NM
    AIS_RANGE_10NM  = 4,  // 10 NM
    AIS_RANGE_20NM  = 5   // 20 NM
} AisRange;

// Create the AIS radar display on the given screen (screen_num 0-4).
void ais_display_create(int screen_num);

// Redraw the AIS display with current data.
// own_lat, own_lon: own ship position (degrees)
// own_cog: own course over ground (degrees true)
// own_sog: own speed over ground (knots)
void ais_display_update(int screen_num, float own_lat, float own_lon,
                        float own_cog, float own_sog);

// Call from loop(): saves a range changed with the + / - buttons.
void ais_display_poll(void);

// Remove all LVGL objects owned by the AIS display for the given screen.
void ais_display_destroy(int screen_num);

// Signal K updates for other vessels (ctx is the delta's context, e.g.
// "vessels.urn:mrn:imo:mmsi:235012345"). Called from the Signal K task.
void ais_sk_position(const char* ctx, double lat, double lon);
void ais_sk_cog(const char* ctx, double rad);
void ais_sk_sog(const char* ctx, double ms);
void ais_sk_name(const char* ctx, const char* name, const char* mmsi);

#ifdef __cplusplus
}
#endif
