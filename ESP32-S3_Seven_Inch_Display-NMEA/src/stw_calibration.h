// stw_calibration.h — calibration of the NMEA 0183 water speed
//
// A paddlewheel reads high or low by an amount that changes with speed. This
// keeps a table of points (what the sensor says, what the speed really is)
// and corrects every water speed read from an NMEA 0183 sentence (VHW and
// VBW) before anything else sees it. Water speed from NMEA 2000 isn't
// changed. The arithmetic is in stw_cal_math.h.
//
// The points can be typed or drawn on the web page (/stw-cal) or on the
// display (stw_cal_screen.cpp), or worked out by the automatic calibration:
//
//  1. Out: hold a compass heading, and hold each of a few different speeds
//     steady for 15 s. Each steady spell is recorded by itself.
//  2. Back: the opposite heading, at the same speeds.
//  3. Check the curve, then save it, start again or cancel.
//
// Comparing the two directions cancels the current (see stw_cal_math.h).
//
// Everything runs on loop()'s task except stw_cal_correct(), which the NMEA
// 0183 reader calls.

#ifndef STW_CALIBRATION_H
#define STW_CALIBRATION_H

#include <Arduino.h>
#include "stw_cal_math.h"

class WebServer;

void stw_cal_begin();       // load the saved table
void stw_cal_loop();        // from loop(): the automatic calibration

// The sentence a water speed came from
enum StwSource : uint8_t { STW_FROM_VHW = 0, STW_FROM_VBW = 1, STW_SOURCES = 2 };
// Called for every water speed read (m/s): remembers it and returns the corrected one
float stw_cal_correct(StwSource source, float raw_ms);

StwCurve stw_cal_saved();
// Check, save and use a table. Returns nullptr, or what's wrong with it.
const char* stw_cal_save_curve(const StwCurve& c);
void stw_cal_store(const StwCurve& c);   // to storage only (a configuration file being loaded)
uint32_t stw_cal_revision();             // goes up with each save

// Latest readings, NAN if there's nothing recent
struct StwLive {
    float raw;              // sensor's water speed, m/s
    float sog, cog;         // GPS speed (m/s) and true course (degrees)
    float hdg;              // compass heading (degrees), NAN if there isn't a usable one
};
StwLive stw_cal_live();
bool stw_cal_available();   // water speed has been heard, or a table is saved

enum StwRunState : uint8_t {
    STW_RUN_IDLE = 0,
    STW_RUN_OUT,            // step 1
    STW_RUN_BACK,           // step 2
    STW_RUN_REVIEW,         // step 3: save / retry / cancel
    STW_RUN_FAILED,         // retry or cancel
};
void stw_run_start();
void stw_run_next();        // out: turn round; back: finish with the speeds done so far
void stw_run_save();
void stw_run_retry();       // from the beginning
void stw_run_cancel();

struct StwRunView {
    StwRunState state;
    const char *title, *text, *hint;
    int   hold_pct;                             // how much of the steady 15 s is done
    bool  can_next;                             // stw_run_next() would work
    int   n;                                    // speeds recorded on the way out
    int   matched;                              // of those, recorded on the way back
    StwLegPoint out[STW_CAL_MAX_POINTS], back[STW_CAL_MAX_POINTS];
    bool  have[STW_CAL_MAX_POINTS];             // back[i] is recorded
    StwCurve result;                            // review
    const char* quality;                        // "Good", "Fair", "Poor"
    float cur_ms, cur_deg;                      // current found, and where it flows to
};
void stw_run_view(StwRunView* v);

// Web page (/stw-cal), its JSON and commands
void stw_cal_register_routes(WebServer& server);

#endif // STW_CALIBRATION_H
