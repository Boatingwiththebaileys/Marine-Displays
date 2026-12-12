// nmea0183_fields.cpp — values read from NMEA 0183 sentences (see the header)

#include "nmea0183_fields.h"
#include "nmea2000_config.h"   // data_route_value
#include "stw_calibration.h"   // corrects the water speeds
#include <math.h>
#include <string.h>
#include <strings.h>   // strncasecmp
#include <stdlib.h>
#include <ctype.h>
#include <freertos/FreeRTOS.h>   // portMUX

// ── Field IDs (stored in settings: never renumber) ──────────────────────
enum : uint16_t {
    F_BWC_BRG_T = 1000, F_BWC_BRG_M, F_BWC_DIST,
    F_DBK_DEPTH = 1005,
    F_DBS_DEPTH = 1008,
    F_DBT_DEPTH = 1010,
    F_DPT_DEPTH = 1013, F_DPT_OFFSET, F_DPT_WITH_OFFSET,
    F_GGA_LAT = 1020, F_GGA_LON, F_GGA_SATS, F_GGA_HDOP, F_GGA_ALT,
    F_GLL_LAT = 1027, F_GLL_LON,
    F_HDG_HDG_M = 1030, F_HDG_DEV, F_HDG_VAR, F_HDG_HDG_T,
    F_HDM_HDG_M = 1035,
    F_HDT_HDG_T = 1037,
    F_MDA_BARO = 1040, F_MDA_AIR_T, F_MDA_WATER_T, F_MDA_HUMIDITY, F_MDA_DEW,
    F_MDA_TWD_T, F_MDA_TWD_M, F_MDA_TWS,
    F_MTA_AIR_T = 1050,
    F_MTW_WATER_T = 1052,
    F_MWD_TWD_T = 1055, F_MWD_TWD_M, F_MWD_TWS,
    F_MWV_AWA = 1060, F_MWV_AWS, F_MWV_TWA, F_MWV_TWS,
    F_RMB_XTE = 1065, F_RMB_DIST, F_RMB_BRG_T, F_RMB_VMG,
    F_RMC_LAT = 1070, F_RMC_LON, F_RMC_SOG, F_RMC_COG_T, F_RMC_VAR, F_RMC_TIME,
    F_ROT_ROT = 1076,
    F_RPM_ENG1 = 1078, F_RPM_ENG2,
    F_RSA_RUDDER = 1081,
    F_VBW_WATER = 1083, F_VBW_GROUND,
    F_VDR_SET_T = 1086, F_VDR_DRIFT,
    F_VHW_STW = 1089, F_VHW_HDG_T, F_VHW_HDG_M,
    F_VLW_TOTAL = 1093, F_VLW_TRIP,
    F_VTG_COG_T = 1096, F_VTG_COG_M, F_VTG_SOG,
    F_VWR_AWA = 1100, F_VWR_AWS,
    F_VWT_TWA = 1103, F_VWT_TWS,
    F_XDR_PITCH = 1106, F_XDR_ROLL, F_XDR_AIR_T, F_XDR_BARO, F_XDR_HUMIDITY, F_XDR_BATT_V,
    F_XTE_XTE = 1113,
    F_ZDA_TIME = 1115, F_ZDA_DATE,
    F_RMC_DATE = 1117,
};
static_assert((int)F_HDG_HDG_M == (int)N0183_ID_HDG && (int)F_HDM_HDG_M == (int)N0183_ID_HDM && (int)F_HDT_HDG_T == (int)N0183_ID_HDT &&
              (int)F_RMC_SOG == (int)N0183_ID_RMC_SOG && (int)F_RMC_COG_T == (int)N0183_ID_RMC_COG &&
              (int)F_VHW_HDG_T == (int)N0183_ID_VHW_HDG_T && (int)F_VHW_HDG_M == (int)N0183_ID_VHW_HDG_M &&
              (int)F_VTG_COG_T == (int)N0183_ID_VTG_COG && (int)F_VTG_SOG == (int)N0183_ID_VTG_SOG, "IDs in nmea0183_fields.h");

// In dropdown order: sentences alphabetically, then the sentence's fields.
static const N0183FieldInfo FIELDS[] = {
    {F_BWC_BRG_T,      "BWC", "Waypoint Bearing True",       "",        0, "BRG"},
    {F_BWC_BRG_M,      "BWC", "Waypoint Bearing Magnetic",   "",        0, "BRG M"},
    {F_BWC_DIST,       "BWC", "Waypoint Distance",           "m",       1, "DTW"},
    {F_DBK_DEPTH,      "DBK", "Depth Below Keel",            "m_depth", 1, "DBK"},
    {F_DBS_DEPTH,      "DBS", "Depth Below Surface",         "m_depth", 1, "DBS"},
    {F_DBT_DEPTH,      "DBT", "Depth Below Transducer",      "m_depth", 1, "DBT"},
    {F_DPT_DEPTH,      "DPT", "Depth Below Transducer",      "m_depth", 1, "DBT"},
    {F_DPT_OFFSET,     "DPT", "Transducer Offset",           "m_depth", 1, "OFFSET"},
    {F_DPT_WITH_OFFSET,"DPT", "Depth With Offset",           "m_depth", 1, "DEPTH"},
    {F_GGA_LAT,        "GGA", "Latitude",                    "",        6, "LAT"},
    {F_GGA_LON,        "GGA", "Longitude",                   "",        6, "LON"},
    {F_GGA_SATS,       "GGA", "Satellites In Use",           "",        0, "SATS"},
    {F_GGA_HDOP,       "GGA", "HDOP",                        "",        1, "HDOP"},
    {F_GGA_ALT,        "GGA", "Altitude",                    "m_depth", 1, "ALT"},
    {F_GLL_LAT,        "GLL", "Latitude",                    "",        6, "LAT"},
    {F_GLL_LON,        "GLL", "Longitude",                   "",        6, "LON"},
    {F_HDG_HDG_M,      "HDG", "Heading Magnetic",            "",        0, "HDG M"},
    {F_HDG_DEV,        "HDG", "Magnetic Deviation",          "rad",     1, "DEV"},
    {F_HDG_VAR,        "HDG", "Magnetic Variation",          "rad",     1, "VAR"},
    {F_HDG_HDG_T,      "HDG", "Heading True",                "",        0, "HDG T"},
    {F_HDM_HDG_M,      "HDM", "Heading Magnetic",            "",        0, "HDG M"},
    {F_HDT_HDG_T,      "HDT", "Heading True",                "",        0, "HDG T"},
    {F_MDA_BARO,       "MDA", "Barometric Pressure",         "Pa",      0, "BARO"},
    {F_MDA_AIR_T,      "MDA", "Air Temperature",             "K",       1, "AIR"},
    {F_MDA_WATER_T,    "MDA", "Water Temperature",           "K",       1, "SEA"},
    {F_MDA_HUMIDITY,   "MDA", "Humidity",                    "ratio",   0, "HUM"},
    {F_MDA_DEW,        "MDA", "Dew Point",                   "K",       1, "DEW"},
    {F_MDA_TWD_T,      "MDA", "Wind Direction True",         "",        0, "TWD"},
    {F_MDA_TWD_M,      "MDA", "Wind Direction Magnetic",     "",        0, "TWD M"},
    {F_MDA_TWS,        "MDA", "Wind Speed True",             "m/s",     1, "TWS"},
    {F_MTA_AIR_T,      "MTA", "Air Temperature",             "K",       1, "AIR"},
    {F_MTW_WATER_T,    "MTW", "Water Temperature",           "K",       1, "SEA"},
    {F_MWD_TWD_T,      "MWD", "Wind Direction True",         "",        0, "TWD"},
    {F_MWD_TWD_M,      "MWD", "Wind Direction Magnetic",     "",        0, "TWD M"},
    {F_MWD_TWS,        "MWD", "Wind Speed True",             "m/s",     1, "TWS"},
    {F_MWV_AWA,        "MWV", "Wind Angle Apparent",         "",        0, "AWA"},
    {F_MWV_AWS,        "MWV", "Wind Speed Apparent",         "m/s",     1, "AWS"},
    {F_MWV_TWA,        "MWV", "Wind Angle True",             "",        0, "TWA"},
    {F_MWV_TWS,        "MWV", "Wind Speed True",             "m/s",     1, "TWS"},
    {F_RMB_XTE,        "RMB", "Cross Track Error",           "m_depth", 2, "XTE"},
    {F_RMB_DIST,       "RMB", "Waypoint Distance",           "m",       1, "DTW"},
    {F_RMB_BRG_T,      "RMB", "Waypoint Bearing True",       "",        0, "BRG"},
    {F_RMB_VMG,        "RMB", "Waypoint Closing Speed",      "m/s",     1, "VMG"},
    {F_RMC_LAT,        "RMC", "Latitude",                    "",        6, "LAT"},
    {F_RMC_LON,        "RMC", "Longitude",                   "",        6, "LON"},
    {F_RMC_SOG,        "RMC", "Speed Over Ground",           "m/s",     1, "SOG"},
    {F_RMC_COG_T,      "RMC", "Course Over Ground True",     "",        0, "COG"},
    {F_RMC_VAR,        "RMC", "Magnetic Variation",          "rad",     1, "VAR"},
    {F_RMC_TIME,       "RMC", "Time (UTC)",                  "",        0, "TIME"},
    {F_RMC_DATE,       "RMC", "Date (UTC)",                  "",        0, "DATE"},
    {F_ROT_ROT,        "ROT", "Rate of Turn",                "rad",     1, "ROT"},
    {F_RPM_ENG1,       "RPM", "Engine RPM",                  "Hz",      0, "RPM"},
    {F_RPM_ENG2,       "RPM", "Engine 2 RPM",                "Hz",      0, "RPM 2"},
    {F_RSA_RUDDER,     "RSA", "Rudder Angle",                "rad",     1, "RUD"},
    {F_VBW_WATER,      "VBW", "Water Speed Lengthwise",      "m/s",     1, "STW"},
    {F_VBW_GROUND,     "VBW", "Ground Speed Lengthwise",     "m/s",     1, "SOG"},
    {F_VDR_SET_T,      "VDR", "Current Set True",            "",        0, "SET"},
    {F_VDR_DRIFT,      "VDR", "Current Drift",               "m/s",     1, "DRIFT"},
    {F_VHW_STW,        "VHW", "Speed Through Water",         "m/s",     1, "STW"},
    {F_VHW_HDG_T,      "VHW", "Heading True",                "",        0, "HDG T"},
    {F_VHW_HDG_M,      "VHW", "Heading Magnetic",            "",        0, "HDG M"},
    {F_VLW_TOTAL,      "VLW", "Total Log",                   "m",       1, "LOG"},
    {F_VLW_TRIP,       "VLW", "Trip Log",                    "m",       1, "TRIP"},
    {F_VTG_COG_T,      "VTG", "Course Over Ground True",     "",        0, "COG"},
    {F_VTG_COG_M,      "VTG", "Course Over Ground Magnetic", "",        0, "COG M"},
    {F_VTG_SOG,        "VTG", "Speed Over Ground",           "m/s",     1, "SOG"},
    {F_VWR_AWA,        "VWR", "Wind Angle Apparent",         "",        0, "AWA"},
    {F_VWR_AWS,        "VWR", "Wind Speed Apparent",         "m/s",     1, "AWS"},
    {F_VWT_TWA,        "VWT", "Wind Angle True",             "",        0, "TWA"},
    {F_VWT_TWS,        "VWT", "Wind Speed True",             "m/s",     1, "TWS"},
    {F_XDR_PITCH,      "XDR", "Pitch",                       "rad",     1, "PITCH"},
    {F_XDR_ROLL,       "XDR", "Roll",                        "rad",     1, "ROLL"},
    {F_XDR_AIR_T,      "XDR", "Air Temperature",             "K",       1, "AIR"},
    {F_XDR_BARO,       "XDR", "Barometric Pressure",         "Pa",      0, "BARO"},
    {F_XDR_HUMIDITY,   "XDR", "Humidity",                    "ratio",   0, "HUM"},
    {F_XDR_BATT_V,     "XDR", "Battery Voltage",             "V",       2, "BATT"},
    {F_XTE_XTE,        "XTE", "Cross Track Error",           "m_depth", 2, "XTE"},
    {F_ZDA_TIME,       "ZDA", "Time (UTC)",                  "",        0, "TIME"},
    {F_ZDA_DATE,       "ZDA", "Date (UTC)",                  "",        0, "DATE"},
};
static const int FIELD_COUNT = sizeof(FIELDS) / sizeof(FIELDS[0]);

int n0183_field_count() { return FIELD_COUNT; }
const N0183FieldInfo* n0183_field_at(int i) { return (i >= 0 && i < FIELD_COUNT) ? &FIELDS[i] : nullptr; }

const N0183FieldInfo* n0183_field_info(int id) {
    if (id < N0183_FIELD_FIRST || id > N0183_FIELD_LAST) return nullptr;
    for (int i = 0; i < FIELD_COUNT; i++)
        if (FIELDS[i].id == id) return &FIELDS[i];
    return nullptr;
}

bool n0183_decimals_for_label(const char* label, uint8_t* decimals) {
    if (!label || !label[0]) return false;
    for (int i = 0; i < FIELD_COUNT; i++)
        if (strcmp(label, FIELDS[i].label) == 0) { *decimals = FIELDS[i].decimals; return true; }
    return false;
}

const char* n0183_abbrev_for_label(const char* label) {
    if (!label || !label[0]) return nullptr;
    for (int i = 0; i < FIELD_COUNT; i++)
        if (strcmp(label, FIELDS[i].label) == 0) return FIELDS[i].abbrev;
    return nullptr;
}

bool n0183_is_wind_angle(int id) {
    return id == F_MWV_AWA || id == F_MWV_TWA || id == F_VWR_AWA || id == F_VWT_TWA;
}

bool n0183_is_true_heading(int id) {
    return id == F_HDG_HDG_T || id == F_HDT_HDG_T || id == F_VHW_HDG_T;
}

int n0183_angle_kind(int id) {
    switch (id) {
        // Directions: 000-359
        case F_BWC_BRG_T: case F_BWC_BRG_M: case F_HDG_HDG_M: case F_HDG_HDG_T:
        case F_HDM_HDG_M: case F_HDT_HDG_T: case F_MDA_TWD_T: case F_MDA_TWD_M:
        case F_MWD_TWD_T: case F_MWD_TWD_M: case F_RMB_BRG_T: case F_RMC_COG_T:
        case F_VDR_SET_T: case F_VHW_HDG_T: case F_VHW_HDG_M: case F_VTG_COG_T:
        case F_VTG_COG_M:
            return DATA_ANGLE_BEARING;
        // Other angles
        case F_HDG_DEV: case F_HDG_VAR: case F_RMC_VAR: case F_RSA_RUDDER:
        case F_XDR_PITCH: case F_XDR_ROLL:
        case F_MWV_AWA: case F_MWV_TWA: case F_VWR_AWA: case F_VWT_TWA:
            return DATA_ANGLE_PLAIN;
        case F_ROT_ROT:
            return DATA_ANGLE_RATE;
    }
    return DATA_ANGLE_NONE;
}

bool n0183_is_time_field(int id, bool* is_date) {
    bool t = id == F_RMC_TIME || id == F_ZDA_TIME, d = id == F_RMC_DATE || id == F_ZDA_DATE;
    if (is_date) *is_date = d;
    return t || d;
}

// Last time and date from RMC [0] and ZDA [1]. Written on the reader's task,
// read by the displays on the other core, so copied under a lock.
static char dt_iso[2][24];
static portMUX_TYPE dt_mux = portMUX_INITIALIZER_UNLOCKED;

bool n0183_datetime(int id, char* buf, size_t n) {
    int w = (id == F_RMC_TIME || id == F_RMC_DATE) ? 0 : (id == F_ZDA_TIME || id == F_ZDA_DATE) ? 1 : -1;
    if (w < 0 || n == 0) return false;
    portENTER_CRITICAL(&dt_mux);
    strncpy(buf, dt_iso[w], n - 1);
    buf[n - 1] = '\0';
    portEXIT_CRITICAL(&dt_mux);
    return buf[0] != '\0';
}

// ── Sentence fields ──────────────────────────────────────────────────────
static const float KN_MS  = 0.514444f;     // knots → m/s
static const float KMH_MS = 1.0f / 3.6f;
static const float MPH_MS = 0.44704f;
static const float NM_M   = 1852.0f;
static const float FT_M   = 0.3048f;
static const float FATH_M = 1.8288f;
static const float D2R    = 0.017453293f;
static const float C_K    = 273.15f;

#define MAX_FIELDS 41
struct Sentence {
    char buf[100];
    const char* f[MAX_FIELDS];
    int n;
    const char* str(int i) const { return i < n ? f[i] : ""; }
    char ch(int i) const { return (char)toupper((unsigned char)str(i)[0]); }
    bool num(int i, float* v) const {
        const char* s = str(i);
        if (!*s) return false;
        char* end;
        double d = strtod(s, &end);
        if (end == s || !isfinite(d)) return false;
        *v = (float)d;
        return true;
    }
    // ddmm.mmmm (latitude) or dddmm.mmmm (longitude) at i, hemisphere at i + 1
    bool latlon(int i, float* v) const {
        const char* s = str(i);
        if (!*s) return false;
        char* end;
        double x = strtod(s, &end);
        if (end == s) return false;
        int deg = (int)(x / 100.0);
        double d = deg + (x - deg * 100.0) / 60.0;
        char h = ch(i + 1);
        if (h == 'S' || h == 'W') d = -d;
        else if (h != 'N' && h != 'E') return false;
        *v = (float)d;
        return true;
    }
};

static void put(uint16_t id, float v) {
    if (isfinite(v)) data_route_value(id, v);
}

static float norm360(float d) {
    d = fmodf(d, 360.0f);
    return d < 0 ? d + 360.0f : d;
}

// A speed with its unit letter: N knots, K km/h, M m/s, S statute mph
static bool speed_ms(const Sentence& s, int i, char unit, float* v) {
    if (!s.num(i, v)) return false;
    switch (unit) {
        case 'N': *v *= KN_MS; return true;
        case 'K': *v *= KMH_MS; return true;
        case 'M': return true;
        case 'S': *v *= MPH_MS; return true;
        default:  return false;
    }
}

// Depth from a DBK / DBS / DBT sentence: metres, else feet, else fathoms
static bool depth_m(const Sentence& s, float* v) {
    if (s.num(3, v)) return true;
    if (s.num(1, v)) { *v *= FT_M; return true; }
    if (s.num(5, v)) { *v *= FATH_M; return true; }
    return false;
}

static bool contains_ci(const char* hay, const char* needle) {
    size_t n = strlen(needle);
    for (; *hay; hay++)
        if (strncasecmp(hay, needle, n) == 0) return true;
    return false;
}

// "hhmmss(.ss)" at field i
static bool hms(const Sentence& s, int i, int* h, int* m, int* sec) {
    const char* p = s.str(i);
    if (strlen(p) < 6) return false;
    for (int k = 0; k < 6; k++) if (!isdigit((unsigned char)p[k])) return false;
    *h = (p[0] - '0') * 10 + (p[1] - '0');
    *m = (p[2] - '0') * 10 + (p[3] - '0');
    *sec = (p[4] - '0') * 10 + (p[5] - '0');
    return *h < 24 && *m < 60 && *sec < 61;
}

// Keep a time and date for the Time / Date fields (w: 0 RMC, 1 ZDA)
static void put_datetime(int w, int y, int mo, int d, int h, int mi, int sec,
                         uint16_t time_id, uint16_t date_id) {
    if (y < 2000 || y > 2099 || mo < 1 || mo > 12 || d < 1 || d > 31) return;
    char b[24];
    snprintf(b, sizeof(b), "%04d-%02d-%02dT%02d:%02d:%02d", y, mo, d, h, mi, sec);
    portENTER_CRITICAL(&dt_mux);
    memcpy(dt_iso[w], b, sizeof(b));
    portEXIT_CRITICAL(&dt_mux);
    // The values only mark when they arrived; the text comes from n0183_datetime
    put(time_id, (float)(h * 3600 + mi * 60 + sec));
    put(date_id, (float)((y % 100) * 10000 + mo * 100 + d));
}

// XDR: groups of type, value, unit, name
static void parse_xdr(const Sentence& s) {
    for (int i = 1; i + 3 <= s.n; i += 4) {
        char type = s.ch(i), unit = s.ch(i + 2);
        const char* name = s.str(i + 3);
        float v;
        if (!s.num(i + 1, &v)) continue;
        switch (type) {
            case 'A':                                  // angle, degrees
                if (unit != 'D') break;
                if (contains_ci(name, "PITCH") || contains_ci(name, "PTCH")) put(F_XDR_PITCH, v * D2R);
                else if (contains_ci(name, "ROLL") || contains_ci(name, "HEEL")) put(F_XDR_ROLL, v * D2R);
                break;
            case 'C':                                  // temperature
                if (!contains_ci(name, "AIR")) break;
                if (unit == 'C') put(F_XDR_AIR_T, v + C_K);
                else if (unit == 'F') put(F_XDR_AIR_T, (v - 32.0f) / 1.8f + C_K);
                break;
            case 'P':                                  // pressure
                if (name[0] && !contains_ci(name, "BARO") && !contains_ci(name, "AIR")) break;
                if (unit == 'B') put(F_XDR_BARO, v * 100000.0f);
                else if (unit == 'P') put(F_XDR_BARO, v);
                break;
            case 'H':                                  // humidity, percent
                if (unit == 'P') put(F_XDR_HUMIDITY, v / 100.0f);
                break;
            case 'U':                                  // voltage
                if (unit == 'V' && contains_ci(name, "BAT")) put(F_XDR_BATT_V, v);
                break;
        }
    }
}

void n0183_parse_sentence(const char* line, size_t len) {
    if (!line || len < 7 || line[0] != '$') return;    // '!' = AIS, not handled here
    Sentence s;
    if (len >= sizeof(s.buf)) len = sizeof(s.buf) - 1;
    memcpy(s.buf, line, len);
    s.buf[len] = '\0';
    char* star = strchr(s.buf, '*');
    if (star) *star = '\0';
    s.n = 0;
    s.f[s.n++] = s.buf + 1;                            // address, without '$'
    for (char* p = s.buf + 1; *p; p++) {
        if (*p == ',') {
            *p = '\0';
            if (s.n < MAX_FIELDS) s.f[s.n++] = p + 1;
        }
    }

    // Address: 2-letter talker + 3-letter type. Proprietary sentences
    // ("PGRME") aren't read.
    const char* addr = s.f[0];
    size_t alen = strlen(addr);
    if (alen < 5 || addr[0] == 'P') return;
    const char* t = addr + alen - 3;
    float v, w;

    if (!strcmp(t, "BWC")) {
        if (s.num(6, &v)) put(F_BWC_BRG_T, v);
        if (s.num(8, &v)) put(F_BWC_BRG_M, v);
        if (s.num(10, &v)) put(F_BWC_DIST, v * NM_M);
    } else if (!strcmp(t, "DBK")) {
        if (depth_m(s, &v)) put(F_DBK_DEPTH, v);
    } else if (!strcmp(t, "DBS")) {
        if (depth_m(s, &v)) put(F_DBS_DEPTH, v);
    } else if (!strcmp(t, "DBT")) {
        if (depth_m(s, &v)) put(F_DBT_DEPTH, v);
    } else if (!strcmp(t, "DPT")) {
        // Offset: + = transducer to waterline, - = transducer to keel
        if (s.num(1, &v)) {
            put(F_DPT_DEPTH, v);
            if (s.num(2, &w)) { put(F_DPT_OFFSET, w); put(F_DPT_WITH_OFFSET, v + w); }
        }
    } else if (!strcmp(t, "GGA")) {
        if (s.ch(6) != '0' && s.str(6)[0]) {          // fix quality 0 = no fix
            if (s.latlon(2, &v)) put(F_GGA_LAT, v);
            if (s.latlon(4, &v)) put(F_GGA_LON, v);
            if (s.num(9, &v)) put(F_GGA_ALT, v);
        }
        if (s.num(7, &v)) put(F_GGA_SATS, v);
        if (s.num(8, &v)) put(F_GGA_HDOP, v);
    } else if (!strcmp(t, "GLL")) {
        if (s.ch(6) != 'V') {
            if (s.latlon(1, &v)) put(F_GLL_LAT, v);
            if (s.latlon(3, &v)) put(F_GLL_LON, v);
        }
    } else if (!strcmp(t, "HDG")) {
        // Sensor heading, deviation and variation (E +, W -)
        if (s.num(1, &v)) {
            float dev = 0, var;
            if (s.num(2, &dev)) {
                if (s.ch(3) == 'W') dev = -dev;
                put(F_HDG_DEV, dev * D2R);
            }
            float mag = norm360(v + dev);
            put(F_HDG_HDG_M, mag);
            if (s.num(4, &var)) {
                if (s.ch(5) == 'W') var = -var;
                put(F_HDG_VAR, var * D2R);
                put(F_HDG_HDG_T, norm360(mag + var));
            }
        }
    } else if (!strcmp(t, "HDM")) {
        if (s.num(1, &v)) put(F_HDM_HDG_M, v);
    } else if (!strcmp(t, "HDT")) {
        if (s.num(1, &v)) put(F_HDT_HDG_T, v);
    } else if (!strcmp(t, "MDA")) {
        if (s.num(3, &v)) put(F_MDA_BARO, v * 100000.0f);           // bars
        else if (s.num(1, &v)) put(F_MDA_BARO, v * 3386.39f);       // inches of mercury
        if (s.num(5, &v)) put(F_MDA_AIR_T, v + C_K);
        if (s.num(7, &v)) put(F_MDA_WATER_T, v + C_K);
        if (s.num(9, &v)) put(F_MDA_HUMIDITY, v / 100.0f);
        if (s.num(11, &v)) put(F_MDA_DEW, v + C_K);
        if (s.num(13, &v)) put(F_MDA_TWD_T, v);
        if (s.num(15, &v)) put(F_MDA_TWD_M, v);
        if (speed_ms(s, 19, 'M', &v) || speed_ms(s, 17, 'N', &v)) put(F_MDA_TWS, v);
    } else if (!strcmp(t, "MTA")) {
        if (s.num(1, &v)) put(F_MTA_AIR_T, v + C_K);
    } else if (!strcmp(t, "MTW")) {
        if (s.num(1, &v)) put(F_MTW_WATER_T, v + C_K);
    } else if (!strcmp(t, "MWD")) {
        if (s.num(1, &v)) put(F_MWD_TWD_T, v);
        if (s.num(3, &v)) put(F_MWD_TWD_M, v);
        if (speed_ms(s, 7, 'M', &v) || speed_ms(s, 5, 'N', &v)) put(F_MWD_TWS, v);
    } else if (!strcmp(t, "MWV")) {
        // angle, R (apparent) / T (true), speed, unit, status
        if (s.ch(5) == 'V') return;
        bool app = s.ch(2) == 'R';
        if (!app && s.ch(2) != 'T') return;
        if (s.num(1, &v)) put(app ? F_MWV_AWA : F_MWV_TWA, norm360(v));
        if (speed_ms(s, 3, s.ch(4), &v)) put(app ? F_MWV_AWS : F_MWV_TWS, v);
    } else if (!strcmp(t, "RMB")) {
        if (s.ch(1) == 'V') return;
        if (s.num(2, &v)) put(F_RMB_XTE, (s.ch(3) == 'L' ? -v : v) * NM_M);   // - = steer left
        if (s.num(10, &v)) put(F_RMB_DIST, v * NM_M);
        if (s.num(11, &v)) put(F_RMB_BRG_T, v);
        if (s.num(12, &v)) put(F_RMB_VMG, v * KN_MS);
    } else if (!strcmp(t, "RMC")) {
        int h, mi, sec;                                // time and date "ddmmyy", fix or not
        const char* dt = s.str(9);
        if (hms(s, 1, &h, &mi, &sec) && strlen(dt) == 6)
            put_datetime(0, 2000 + (dt[4] - '0') * 10 + (dt[5] - '0'), (dt[2] - '0') * 10 + (dt[3] - '0'),
                         (dt[0] - '0') * 10 + (dt[1] - '0'), h, mi, sec, F_RMC_TIME, F_RMC_DATE);
        if (s.ch(2) != 'A') return;                    // V = no fix
        if (s.latlon(3, &v)) put(F_RMC_LAT, v);
        if (s.latlon(5, &v)) put(F_RMC_LON, v);
        if (s.num(7, &v)) put(F_RMC_SOG, v * KN_MS);
        if (s.num(8, &v)) put(F_RMC_COG_T, v);
        if (s.num(10, &v)) put(F_RMC_VAR, (s.ch(11) == 'W' ? -v : v) * D2R);
    } else if (!strcmp(t, "ROT")) {
        if (s.ch(2) != 'V' && s.num(1, &v)) put(F_ROT_ROT, v / 60.0f * D2R);   // °/min → rad/s
    } else if (!strcmp(t, "RPM")) {
        // source (E engine / S shaft), number, rpm, pitch, status
        if (s.ch(1) != 'E' || s.ch(5) == 'V' || !s.num(3, &v)) return;
        float eng = 1;
        s.num(2, &eng);
        if (eng <= 1) put(F_RPM_ENG1, v / 60.0f);
        else if (eng == 2) put(F_RPM_ENG2, v / 60.0f);
    } else if (!strcmp(t, "RSA")) {
        if (s.ch(2) != 'V' && s.num(1, &v)) put(F_RSA_RUDDER, v * D2R);
    } else if (!strcmp(t, "VBW")) {
        if (s.ch(3) != 'V' && s.num(1, &v)) put(F_VBW_WATER, stw_cal_correct(STW_FROM_VBW, v * KN_MS));
        if (s.ch(6) != 'V' && s.num(4, &v)) put(F_VBW_GROUND, v * KN_MS);
    } else if (!strcmp(t, "VDR")) {
        if (s.num(1, &v)) put(F_VDR_SET_T, v);
        if (s.num(5, &v)) put(F_VDR_DRIFT, v * KN_MS);
    } else if (!strcmp(t, "VHW")) {
        if (s.num(1, &v)) put(F_VHW_HDG_T, v);
        if (s.num(3, &v)) put(F_VHW_HDG_M, v);
        if (s.num(5, &v)) put(F_VHW_STW, stw_cal_correct(STW_FROM_VHW, v * KN_MS));
        else if (s.num(7, &v)) put(F_VHW_STW, stw_cal_correct(STW_FROM_VHW, v * KMH_MS));
    } else if (!strcmp(t, "VLW")) {
        if (s.num(1, &v)) put(F_VLW_TOTAL, v * NM_M);
        if (s.num(3, &v)) put(F_VLW_TRIP, v * NM_M);
    } else if (!strcmp(t, "VTG")) {
        if (s.ch(2) == 'T') {                          // cog,T,cog,M,kn,N,km/h,K
            if (s.num(1, &v)) put(F_VTG_COG_T, v);
            if (s.num(3, &v)) put(F_VTG_COG_M, v);
            if (s.num(5, &v)) put(F_VTG_SOG, v * KN_MS);
            else if (s.num(7, &v)) put(F_VTG_SOG, v * KMH_MS);
        } else {                                       // older form: cogT,cogM,kn,km/h
            if (s.num(1, &v)) put(F_VTG_COG_T, v);
            if (s.num(2, &v)) put(F_VTG_COG_M, v);
            if (s.num(3, &v)) put(F_VTG_SOG, v * KN_MS);
        }
    } else if (!strcmp(t, "VWR") || !strcmp(t, "VWT")) {
        // angle 0-180, L/R, kn,N, m/s,M, km/h,K
        bool app = t[2] == 'R';
        if (s.num(1, &v)) {
            char side = s.ch(2);
            if (side == 'L') put(app ? F_VWR_AWA : F_VWT_TWA, norm360(360.0f - v));
            else if (side == 'R') put(app ? F_VWR_AWA : F_VWT_TWA, norm360(v));
        }
        if (speed_ms(s, 5, 'M', &v) || speed_ms(s, 3, 'N', &v) || speed_ms(s, 7, 'K', &v))
            put(app ? F_VWR_AWS : F_VWT_TWS, v);
    } else if (!strcmp(t, "XDR")) {
        parse_xdr(s);
    } else if (!strcmp(t, "ZDA")) {
        int h, mi, sec;
        float d, mo, y;
        if (hms(s, 1, &h, &mi, &sec) && s.num(2, &d) && s.num(3, &mo) && s.num(4, &y))
            put_datetime(1, (int)y, (int)mo, (int)d, h, mi, sec, F_ZDA_TIME, F_ZDA_DATE);
    } else if (!strcmp(t, "XTE")) {
        if (s.ch(1) == 'V' || s.ch(2) == 'V') return;
        if (s.num(3, &v)) put(F_XTE_XTE, (s.ch(4) == 'L' ? -v : v) * NM_M);
    }
}
