// anchor_gps.h — the anchor alarm's view of the boat's position
//
// Leaves out bad fixes and notices when the position stops arriving. One per
// anchor screen, as each can have its own position source (screen_sources.h).
// No Arduino or LVGL here, so it can be tested on a PC.
#pragma once

#include <math.h>
#include <stdint.h>

// No position for this long = GPS lost, which raises the alarm
#define ANCHOR_GPS_LOST_MS  10000

// Bad fixes: a position further from the last good one than the boat could
// have moved (BASE + SPEED x seconds since) is ignored, unless the fixes keep
// agreeing on the new place for ACCEPT_MS. (GPSs send several fixes a second,
// so that's a time, not a count.)
#define BAD_FIX_BASE_M      10.0f
#define BAD_FIX_SPEED_MS    5.0f       // about 10 kn
#define BAD_FIX_ACCEPT_MS   5000

static inline float anchor_distance_m(float lat1, float lon1, float lat2, float lon2) {
    const float R = 6371000.0f, RAD = 0.01745329252f;
    float dlat = (lat2 - lat1) * RAD;
    float dlon = (lon2 - lon1) * RAD;
    float a = sinf(dlat / 2) * sinf(dlat / 2) +
              cosf(lat1 * RAD) * cosf(lat2 * RAD) * sinf(dlon / 2) * sinf(dlon / 2);
    return R * 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
}

struct AnchorGps {
    enum Event { NOTHING, JUMPED, MOVED, BACK };   // for the log

    // Feed it the latest position and when that arrived (millis, 0 = never),
    // every 100 ms or so whether or not it's new.
    Event update(uint32_t now, float new_lat, float new_lon, uint32_t pos_ms) {
        if (!started) { started = true; start_ms = now; }
        // A read that fails (NAN or 0) isn't a lost GPS: that goes by the age of the last fix
        const bool fresh = pos_ms != 0 && pos_ms != seen_ms && !isnan(new_lat) && !isnan(new_lon);
        if (fresh) seen_ms = pos_ms;
        // Signed: the position is stamped by another task, so it can be newer than now
        ok = seen_ms != 0 && (int32_t)(now - seen_ms) < ANCHOR_GPS_LOST_MS;
        if (!fresh) return NOTHING;
        if (isnan(good_lat)) { accept(now, new_lat, new_lon); return NOTHING; }   // first fix

        if (anchor_distance_m(good_lat, good_lon, new_lat, new_lon) <= reach(now - good_ms)) {
            bool was_jumping = jumping;
            accept(now, new_lat, new_lon);
            return was_jumping ? BACK : NOTHING;
        }
        // Too far. Is it near the last such fix, and have they held long enough?
        bool agrees = jumping &&
            anchor_distance_m(jump_lat, jump_lon, new_lat, new_lon) <= reach(now - jump_ms);
        if (!agrees) jump_first_ms = now;
        jumping = true;
        jump_lat = new_lat; jump_lon = new_lon; jump_ms = now;
        if (now - jump_first_ms >= BAD_FIX_ACCEPT_MS) { accept(now, new_lat, new_lon); return MOVED; }
        return agrees ? NOTHING : JUMPED;
    }

    // The position to use: NAN while the GPS is lost
    float lat() const { return ok ? good_lat : NAN; }
    float lon() const { return ok ? good_lon : NAN; }

    // Lost, after having had ANCHOR_GPS_LOST_MS to find a position at start-up
    bool lost(uint32_t now) const {
        return !ok && (seen_ms != 0 || (started && now - start_ms >= ANCHOR_GPS_LOST_MS));
    }

private:
    static float reach(uint32_t ms) { return BAD_FIX_BASE_M + BAD_FIX_SPEED_MS * (float)ms / 1000.0f; }
    void accept(uint32_t now, float a, float o) { good_lat = a; good_lon = o; good_ms = now; jumping = false; }

    bool     ok = false, started = false, jumping = false;
    float    good_lat = NAN, good_lon = NAN, jump_lat = NAN, jump_lon = NAN;
    uint32_t start_ms = 0, seen_ms = 0, good_ms = 0, jump_ms = 0, jump_first_ms = 0;
};
