// screen_sources.h — where the Wind, AIS, Position, Anchor and Attitude
// screens get their data
//
// Each of these screens reads a fixed set of inputs. Which data field feeds
// each input is set per screen in ScreenConfig::src_path[slot]: an NMEA 2000
// field, an NMEA 0183 field or a custom path, like any field dropdown.
// An empty slot means the input's default (below), so screens saved before
// this setting existed keep working as they did; "0" means None.

#ifndef SCREEN_SOURCES_H
#define SCREEN_SOURCES_H

#include <Arduino.h>
#include "screen_config_c_api.h"
#include "nmea2000_config.h"

// Slots, per display type (index into src_path)
enum { WIND_SRC_AWA, WIND_SRC_AWS, WIND_SRC_TWA, WIND_SRC_TWS, WIND_SRC_TWD, WIND_SRC_HDG,
       WIND_SRC_VAR, WIND_SRC_STW, WIND_SRC_SOG, WIND_SRC_COG, WIND_SRC_SET, WIND_SRC_DRIFT };
enum { OWN_SRC_LAT, OWN_SRC_LON, OWN_SRC_COG, OWN_SRC_SOG, OWN_SRC_HDG };   // AIS, Anchor (no HDG)
enum { POS_SRC_LAT, POS_SRC_LON, POS_SRC_TIME };
enum { ATT_SRC_PITCH, ATT_SRC_ROLL, ATT_SRC_ROT };

struct SrcSlot {
    const char* name;      // on the settings page
    N2kField def;          // default field
};

// The input slots of a display type; nullptr (count 0) if it has none
inline const SrcSlot* screen_src_slots(int display_type, int* count) {
    static const SrcSlot wind[] = {
        {"Apparent Wind Angle", N2K_WIND_ANGLE_APPARENT}, {"Apparent Wind Speed", N2K_WIND_SPEED_APPARENT},
        {"True Wind Angle", N2K_WIND_ANGLE_TRUE},         {"True Wind Speed", N2K_WIND_SPEED_TRUE},
        {"True Wind Direction", N2K_WIND_DIRECTION_TRUE}, {"Heading", N2K_HEADING},
        {"Magnetic Variation", N2K_MAGNETIC_VARIATION},   {"Speed Through Water", N2K_SPEED_WATER},
        {"Speed Over Ground", N2K_SOG},                   {"Course Over Ground", N2K_COG},
        {"Current Set", N2K_CURRENT_SET},                 {"Current Drift", N2K_CURRENT_DRIFT}};
    static const SrcSlot ais[] = {
        {"Latitude", N2K_LATITUDE}, {"Longitude", N2K_LONGITUDE},
        {"Course Over Ground", N2K_COG}, {"Speed Over Ground", N2K_SOG}, {"Heading", N2K_HEADING}};
    static const SrcSlot anchor[] = {
        {"Latitude", N2K_LATITUDE}, {"Longitude", N2K_LONGITUDE},
        {"Course Over Ground", N2K_COG}, {"Speed Over Ground", N2K_SOG}};
    static const SrcSlot position[] = {
        {"Latitude", N2K_LATITUDE}, {"Longitude", N2K_LONGITUDE}, {"Time", N2K_GNSS_DATETIME}};
    static const SrcSlot attitude[] = {
        {"Pitch", N2K_PITCH}, {"Roll", N2K_ROLL}, {"Rate of Turn", N2K_RATE_OF_TURN}};
#define SRC_RET(a) do { *count = (int)(sizeof(a) / sizeof(a[0])); return a; } while (0)
    switch (display_type) {
        case DISPLAY_TYPE_WIND:     SRC_RET(wind);
        case DISPLAY_TYPE_AIS:      SRC_RET(ais);
        case DISPLAY_TYPE_ANCHOR:   SRC_RET(anchor);
        case DISPLAY_TYPE_POSITION: SRC_RET(position);
        case DISPLAY_TYPE_ATTITUDE: SRC_RET(attitude);
    }
#undef SRC_RET
    *count = 0;
    return nullptr;
}

// True if screen s uses the default source for slot k (nothing chosen)
inline bool screen_src_is_default(int s, int k) {
    return s < 0 || s >= NUM_SCREENS || k < 0 || k >= SRC_SLOTS || screen_configs[s].src_path[k][0] == '\0';
}

// The path screen s reads for slot k: the chosen one, or the default. "" = None.
inline String screen_src_path(int s, int k) {
    if (s < 0 || s >= NUM_SCREENS || k < 0 || k >= SRC_SLOTS) return String();
    const char* p = screen_configs[s].src_path[k];
    if (p[0] == '\0') {
        int n;
        const SrcSlot* sl = screen_src_slots(screen_configs[s].display_type, &n);
        return (sl && k < n) ? String((int)sl[k].def) : String();
    }
    if (strcmp(p, "0") == 0) return String();
    return String(p);
}

#endif // SCREEN_SOURCES_H
