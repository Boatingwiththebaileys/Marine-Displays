// ais_targets.h — the list of AIS targets
//
// Holds up to AIS_MAX_TARGETS. When it's full, a new target takes the slot of
// one not heard from for AIS_TARGET_EXPIRE_MS, or else of the farthest one if
// the new one is nearer, so the list keeps the nearest vessels.
// Names have their own list: they arrive rarely, and on NMEA 2000 separately
// from positions, so a target that gets its slot later still has its name.
// No Arduino or LVGL here, so it can be tested on a PC. Not thread safe: the
// caller holds a mutex.
#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

#define AIS_MAX_TARGETS       50
#define AIS_TARGET_EXPIRE_MS  600000u    // 10 minutes
#define AIS_NAME_CACHE        256

struct AisTarget {
    float lat, lon;     // degrees
    float cog;          // degrees true
    float sog;          // knots
    uint32_t mmsi;      // 0 = unknown (Signal K vessels without one)
    uint32_t seen_ms;   // when its position last arrived
    char  name[21];
};

struct AisName { uint32_t mmsi; char name[21]; };

struct AisTargets {
    AisTarget* t;       // AIS_MAX_TARGETS of them
    AisName* names;     // AIS_NAME_CACHE of them, zeroed
    int count;
    int next_name;

    // now: millis() taken while holding the mutex. An earlier one could be
    // before seen_ms, and a target just heard would count as expired.
    static bool expired(const AisTarget& a, uint32_t now) { return now - a.seen_ms > AIS_TARGET_EXPIRE_MS; }

    // Adds or updates a[mmsi]. own_lat/own_lon: the boat, NAN if unknown.
    // False if there's no room and the target is farther than all the others.
    bool put(const AisTarget& a, uint32_t now, float own_lat, float own_lon) {
        if (!(fabsf(a.lat) <= 90.0f && fabsf(a.lon) <= 180.0f)) return false;   // also NAN
        int i = find(a.mmsi);
        if (i < 0) i = slot_for(a, now, own_lat, own_lon);
        if (i < 0) return false;
        t[i] = a;
        t[i].seen_ms = now;
        if (!t[i].name[0]) {
            const AisName* n = find_name(a.mmsi);
            if (n) memcpy(t[i].name, n->name, sizeof(t[i].name));
        }
        return true;
    }

    void put_name(uint32_t mmsi, const char* name) {
        if (mmsi == 0 || !name || !name[0]) return;
        AisName* n = find_name(mmsi);
        if (!n) {
            n = &names[next_name];              // the oldest entry
            next_name = (next_name + 1) % AIS_NAME_CACHE;
            n->mmsi = mmsi;
        }
        copy_name(n->name, name);
        int i = find(mmsi);
        if (i >= 0) copy_name(t[i].name, name);
    }

    static void copy_name(char (&to)[21], const char* from) {
        strncpy(to, from, sizeof(to) - 1);
        to[sizeof(to) - 1] = '\0';
    }

private:
    int find(uint32_t mmsi) const {
        if (mmsi != 0)
            for (int i = 0; i < count; i++) if (t[i].mmsi == mmsi) return i;
        return -1;
    }
    AisName* find_name(uint32_t mmsi) {
        if (mmsi != 0)
            for (int i = 0; i < AIS_NAME_CACHE; i++) if (names[i].mmsi == mmsi) return &names[i];
        return nullptr;
    }
    // Distance squared, only for comparing
    static float far2(float lat, float lon, const AisTarget& a) {
        float dlon = a.lon - lon;
        if (dlon > 180.0f) dlon -= 360.0f; else if (dlon < -180.0f) dlon += 360.0f;
        dlon *= cosf(lat * 0.01745329252f);
        float dlat = a.lat - lat;
        return dlat * dlat + dlon * dlon;
    }
    int slot_for(const AisTarget& a, uint32_t now, float own_lat, float own_lon) {
        if (count < AIS_MAX_TARGETS) return count++;
        int oldest = 0;
        for (int i = 1; i < count; i++)
            if (now - t[i].seen_ms > now - t[oldest].seen_ms) oldest = i;
        // With no position for the boat, nearest can't be told: keep the newest
        if (expired(t[oldest], now) || isnan(own_lat) || isnan(own_lon)) return oldest;
        int farthest = 0;
        for (int i = 1; i < count; i++)
            if (far2(own_lat, own_lon, t[i]) > far2(own_lat, own_lon, t[farthest])) farthest = i;
        return far2(own_lat, own_lon, a) < far2(own_lat, own_lon, t[farthest]) ? farthest : -1;
    }
};
