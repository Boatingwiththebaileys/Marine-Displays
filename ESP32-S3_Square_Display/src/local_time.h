// Local time from the display's UTC clock, using the Device page settings:
// a fixed offset from UTC plus an optional BST (UK summer time) hour.
#pragma once
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>

extern int16_t tz_offset_min;   // offset from UTC in minutes (-720 .. +840)
extern bool    tz_bst;          // add 1 hour during UK summer time

#define TZ_OFFSET_MIN_MIN  (-720)
#define TZ_OFFSET_MIN_MAX  (840)

// Days since 1970-01-01 for a civil date (proleptic Gregorian).
static inline int64_t lt_days_from_civil(int y, int m, int d) {
    y -= m <= 2;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    int64_t yoe = y - era * 400;
    int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

static inline void lt_civil_from_days(int64_t z, int& y, int& m, int& d) {
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    int64_t doe = z - era * 146097;
    int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    int64_t mp  = (5 * doy + 2) / 153;
    d = (int)(doy - (153 * mp + 2) / 5 + 1);
    m = (int)(mp < 10 ? mp + 3 : mp - 9);
    y = (int)(yoe + era * 400 + (m <= 2));
}

// Seconds since 1970 of 01:00 UTC on the last Sunday of the month.
static inline int64_t lt_last_sunday_0100(int y, int m) {
    int64_t last = lt_days_from_civil(y, m + 1, 1) - 1;    // last day of month
    int wd = (int)(((last + 4) % 7 + 7) % 7);               // 0 = Sunday
    return (last - wd) * 86400 + 3600;
}

// True if BST applies at this UTC time (last Sunday of March 01:00 UTC to
// last Sunday of October 01:00 UTC).
static inline bool lt_is_bst(int64_t utc, int year) {
    return utc >= lt_last_sunday_0100(year, 3) && utc < lt_last_sunday_0100(year, 10);
}

// Convert "YYYY-MM-DDTHH:MM:SS..." (UTC) to local time.
// Fills y/mo/d/h/mi/s and label ("UTC", "BST", "GMT", "UTC+5:30" ...).
// Returns false if the text can't be read.
static inline bool local_time_from_utc(const char* iso, int& y, int& mo, int& d,
                                       int& h, int& mi, int& s,
                                       char* label, size_t label_sz) {
    if (!iso || sscanf(iso, "%d-%d-%dT%d:%d:%d", &y, &mo, &d, &h, &mi, &s) != 6 ||
        mo < 1 || mo > 12 || d < 1 || d > 31) return false;
    int64_t t = lt_days_from_civil(y, mo, d) * 86400 + h * 3600 + mi * 60 + s;
    int off = tz_offset_min;
    if (off < TZ_OFFSET_MIN_MIN || off > TZ_OFFSET_MIN_MAX) off = 0;
    bool summer = tz_bst && lt_is_bst(t, y);
    int total = off + (summer ? 60 : 0);
    t += (int64_t)total * 60;
    int64_t days = t / 86400, rem = t % 86400;
    if (rem < 0) { rem += 86400; days--; }
    lt_civil_from_days(days, y, mo, d);
    h = (int)(rem / 3600); mi = (int)(rem % 3600 / 60); s = (int)(rem % 60);
    if (label && label_sz) {
        if (off == 0 && tz_bst)      snprintf(label, label_sz, summer ? "BST" : "GMT");
        else if (total == 0)         snprintf(label, label_sz, "UTC");
        else {
            int a = total < 0 ? -total : total;
            if (a % 60) snprintf(label, label_sz, "UTC%c%d:%02d", total < 0 ? '-' : '+', a / 60, a % 60);
            else        snprintf(label, label_sz, "UTC%c%d", total < 0 ? '-' : '+', a / 60);
        }
    }
    return true;
}
