// nmea0183_fields.h — values read from NMEA 0183 sentences
//
// Each value the display can show from an NMEA 0183 sentence has a fixed
// numeric ID from N0183_FIELD_FIRST up. It's stored in the screen settings as
// a decimal string, like the NMEA 2000 fields (N2kField, all below 1000), so
// any field dropdown can hold either kind. IDs are saved in settings: never
// renumber them, only add new ones.
//
// Values are kept in the same SI units as the matching NMEA 2000 fields (m/s,
// K, Pa, m, rad; headings and wind angles in degrees), so the displays and
// unit conversion treat both sources the same way.

#ifndef NMEA0183_FIELDS_H
#define NMEA0183_FIELDS_H

#include <Arduino.h>

#define N0183_FIELD_FIRST 1000
#define N0183_FIELD_LAST  1199

// The fields the water speed calibration reads (stw_calibration.cpp)
enum : uint16_t {
    N0183_ID_HDG = 1030, N0183_ID_HDM = 1035, N0183_ID_HDT = 1037,
    N0183_ID_RMC_SOG = 1072, N0183_ID_RMC_COG = 1073,
    N0183_ID_VHW_HDG_T = 1090, N0183_ID_VHW_HDG_M = 1091,
    N0183_ID_VTG_COG = 1096, N0183_ID_VTG_SOG = 1098,
};

struct N0183FieldInfo {
    uint16_t    id;
    const char* sentence;   // "RMC"
    const char* label;      // "Speed Over Ground": the description shown on the displays
    const char* unit;       // SI unit, as n2k_field_unit()
    uint8_t     decimals;   // for format_display_value()
    const char* abbrev;     // short name for the Gauge + Value screen
};

// Fields in dropdown order: by sentence, alphabetically.
int n0183_field_count();
const N0183FieldInfo* n0183_field_at(int i);

// The field with this ID, or nullptr if there isn't one.
const N0183FieldInfo* n0183_field_info(int id);
inline bool n0183_is_field_id(int id) { return n0183_field_info(id) != nullptr; }

// Decimals / abbreviation for a description, if it is an NMEA 0183 field's
// label. False / nullptr if not.
bool n0183_decimals_for_label(const char* label, uint8_t* decimals);
const char* n0183_abbrev_for_label(const char* label);

// Wind angle off the bow (shown as "45° P" on the value screens)
bool n0183_is_wind_angle(int id);

// A true (not magnetic) heading field
bool n0183_is_true_heading(int id);

// What kind of angle a field is: see DataAngleKind in nmea2000_config.h
int n0183_angle_kind(int id);

// Time / date fields (RMC, ZDA): shown as text. is_date: the date field.
bool n0183_is_time_field(int id, bool* is_date);
// The last time and date from that field's sentence as "YYYY-MM-DDTHH:MM:SS"
// (like g_nav_datetime). False if none has arrived.
bool n0183_datetime(int id, char* buf, size_t n);

// Read the values out of one sentence ("$IIMWV,...*hh", no CR/LF; the
// checksum has already been checked) and hand them to the displays.
// Called on the NMEA 0183 reader's task.
void n0183_parse_sentence(const char* line, size_t len);

#endif // NMEA0183_FIELDS_H
