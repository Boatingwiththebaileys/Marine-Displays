#ifndef VALUE_ALARM_H
#define VALUE_ALARM_H

// One low / high limit or coloured zone, and whether its alarm is showing.
//
// - It starts once the value has been past the limit for a second, so one bad
//   reading doesn't set it off, and ends after 3 seconds back inside.
// - No data is not an alarm: the value shows "--".
// - Dismissed on the screen, it stays off until the value has been inside the
//   limit for 30 seconds, so one hovering at the limit doesn't nag.
//
// No Arduino code in here, so it can be tested on a PC.

#include <stdint.h>

static const uint32_t VALUE_ALARM_ON_MS     = 1000;
static const uint32_t VALUE_ALARM_OFF_MS    = 3000;
static const uint32_t VALUE_ALARM_REARM_MS  = 30000;

struct ValueAlarm {
    // Call often. past: the value is past the limit (false with no data).
    // what: identifies the field and limit; when the settings change it, the
    // alarm starts again from nothing. Returns true while it should show.
    bool update(uint32_t now, bool past, uint32_t what) {
        if (what != what_) { *this = ValueAlarm(); what_ = what; }
        if (past != past_) { past_ = past; since_ = now; }
        const uint32_t held = now - since_;
        if (past_ && held >= VALUE_ALARM_ON_MS) on_ = true;
        if (!past_ && held >= VALUE_ALARM_OFF_MS) on_ = false;
        if (!past_ && held >= VALUE_ALARM_REARM_MS) dismissed_ = false;
        return on_ && !dismissed_;
    }
    void dismiss() { if (on_) dismissed_ = true; }

private:
    uint32_t what_ = 0, since_ = 0;
    bool past_ = false, on_ = false, dismissed_ = false;
};

#endif // VALUE_ALARM_H
