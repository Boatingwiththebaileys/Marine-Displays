#ifndef N2K_SOURCE_LOCK_H
#define N2K_SOURCE_LOCK_H

// One sender per NMEA 2000 field. Two GPSs or two depth sounders send the same
// message, and the value would jump between them, so each field follows one:
//
// - The lowest instance, as soon as it's heard (tank 0 before tank 1). A
//   higher one never takes over from it: that's a different tank or battery,
//   not a spare for this one, so if it stops the field has no data.
// - Of several devices with the same instance, the first heard. If it's quiet
//   for N2K_SOURCE_QUIET_MS, whichever of the others sends next.
//
// No Arduino code in here, so it can be tested on a PC.

#include <stdint.h>

static const uint32_t N2K_SOURCE_QUIET_MS = 10000;

struct N2kSourceLock {
    uint32_t ms = 0;            // when the followed device last sent it, 0 = never heard
    uint32_t other_ms = 0;      // when another last did (its value wasn't used), 0 = never
    uint8_t src = 0, inst = 0;              // the followed device's address and instance
    uint8_t other_src = 0, other_inst = 0;  // the other's

    // True if the value now received from src_/inst_ is to be used
    bool accept(uint32_t now, uint8_t src_, uint8_t inst_) {
        if (now == 0) now = 1;
        const bool same = src_ == src && inst_ == inst;
        if (ms != 0 && !same &&
            (inst_ > inst || (inst_ == inst && now - ms <= N2K_SOURCE_QUIET_MS))) {
            other_ms = now; other_src = src_; other_inst = inst_;
            return false;
        }
        if (ms != 0 && !same) { other_ms = ms; other_src = src; other_inst = inst; }
        ms = now; src = src_; inst = inst_;
        return true;
    }
};

#endif // N2K_SOURCE_LOCK_H
