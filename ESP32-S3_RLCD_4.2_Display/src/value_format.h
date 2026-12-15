#pragma once
// How a reading is written on screen. Every display uses this same file, so
// the same value looks the same on the Square, RLCD and Round displays.
// Keep the copies identical.
//
// Decimals follow the unit the value is shown in:
//   V                          2   12.65 V
//   inHg                       2   29.92 inHg
//   nm, mi, km under 1         2   0.05 nm (cross track)
//   °C, °F, K under 40         1   14.6 °C (sea, air)
//   °C, °F, K 40 and over      0   82 °C (engine)
//   °, %, RPM, PSI, mbar, Pa,
//   Hz, L, gal, s              0   015°, 56 %, 1850 RPM
//   no unit, whole number      0   8 (satellites, gear)
//   anything else              1   6.2 kn, 4.2 m, 3.5 bar, 12.4 A
// 1000 and over never shows decimals. No data shows "--".

#include <math.h>
#include <stdio.h>
#include <string.h>

static inline bool vf_unit_is(const char* unit, const char* u) {
    return unit && strcmp(unit, u) == 0;
}

static inline int value_decimals(float value, const char* unit) {
    float a = fabsf(value);
    if (a >= 1000.0f) return 0;
    if (!unit || !unit[0])
        return (fabsf(value - roundf(value)) < 0.001f) ? 0 : 1;
    if (vf_unit_is(unit, "V") || vf_unit_is(unit, "inHg")) return 2;
    if (vf_unit_is(unit, "nm") || vf_unit_is(unit, "mi") || vf_unit_is(unit, "km"))
        return a < 1.0f ? 2 : 1;
    if (vf_unit_is(unit, "\xC2\xB0" "C") || vf_unit_is(unit, "\xC2\xB0" "F") || vf_unit_is(unit, "K"))
        return a < 40.0f ? 1 : 0;
    static const char* const whole[] = {
        "\xC2\xB0", "%", "RPM", "PSI", "mbar", "Pa", "Hz", "L", "gal", "s"
    };
    for (const char* w : whole)
        if (vf_unit_is(unit, w)) return 0;
    return 1;
}

// Write the reading into buf (number only, the unit is shown separately)
static inline void format_reading(char* buf, size_t n, float value, const char* unit) {
    if (isnan(value)) { snprintf(buf, n, "--"); return; }
    int dp = value_decimals(value, unit);
    snprintf(buf, n, "%.*f", dp, value);
    if (strcmp(buf, "-0") == 0 || strcmp(buf, "-0.0") == 0 || strcmp(buf, "-0.00") == 0)
        memmove(buf, buf + 1, strlen(buf));   // no "-0.0"
}
