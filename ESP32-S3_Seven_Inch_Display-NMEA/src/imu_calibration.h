// imu_calibration.h — IMU calibration for a boat, and the values it gives
//
// A boat can't be turned upside down, so this is a 2D calibration:
//
//  1. Level and still (accelerometer, gyro): the boat at rest, upright, in
//     calm water. The average accelerometer reading is "up" (the level
//     reference for pitch and roll) and the average gyro reading its zero.
//     Forward is the boat's X axis (the readings are in boat axes, from the
//     mounting setting in imu_i2c.h), laid level; starboard is at right
//     angles to both.
//  2. Compass swing (magnetometer, hard and soft iron): two slow, steady
//     circles. Each reading of the earth's field, levelled with the
//     accelerometer, traces an ellipse instead of a circle centred on zero
//     because of iron and electrics near the sensor. A least-squares conic
//     fit finds the ellipse; the calibration is its centre (hard iron) and
//     the 2x2 matrix that makes it a circle (soft iron).
//  3. Review: how good the fit is and the heading error it removes; save,
//     retry the swing, or cancel.
//
// Level (1) and compass (2 + 3) are separate jobs, saved separately, so they
// can be done at different times: level at the dock, the compass later out
// on the water. The compass uses the saved level, or the mounting
// orientation (imu_i2c.h) if level hasn't been set.
//
// The derived values are data fields (imu_i2c.h): magnetic heading, pitch,
// roll and rate of turn. They come from a Madgwick filter (gyro, accelerometer
// and magnetometer fused into one orientation, so the gyro carries quick
// motion and the other two correct its drift), lightly damped. The compass
// calibration is applied to the magnetometer before the filter, the level's
// gyro zero to the gyro, and the level to the pitch and roll. They work
// uncalibrated too, from the mounting setting alone.
//
// Runs on loop(): imu_cal_feed() from the sensor reading, the web handlers
// and the display overlay (imu_cal_screen.cpp) all on the same task.

#ifndef IMU_CALIBRATION_H
#define IMU_CALIBRATION_H

#include <Arduino.h>

class WebServer;

enum ImuCalState : uint8_t {
    IMU_CAL_IDLE = 0,
    IMU_CAL_LEVEL,      // step 1
    IMU_CAL_SWING,      // step 2
    IMU_CAL_REVIEW,     // step 3: result, waiting for save / retry / cancel
    IMU_CAL_FAILED,     // the fit didn't work: retry or cancel
    IMU_CAL_DONE,       // level saved: shown for a few seconds
};

// Derived values from one reading (all NAN if not available)
struct ImuAttitude {
    float heading_deg;  // magnetic, 0-360, + heading offset
    float pitch_rad;    // bow up +
    float roll_rad;     // starboard down +
    float rot_rad_s;    // rate of turn, to starboard +
};

void imu_cal_begin();   // load the saved calibration

// Readings in boat axes (imu_i2c.h): acceleration (m/s2), gyro (rad/s),
// magnetic field (uT).
// Every reading (as often as possible, ~50 / s): updates the filter
void imu_ahrs_update(const float acc[3], const float gyr[3], const float mag[3], float dt);
// The filter's result, damped
ImuAttitude imu_ahrs_get();
// Start the filter again (new sensor, mounting or calibration)
void imu_ahrs_reset();
// 10 readings a second: advances a calibration in progress
void imu_cal_feed(const float acc[3], const float gyr[3], const float mag[3]);

// Calibration control (from the web page or the display's buttons)
void imu_cal_start_level();     // step 1; saved as soon as it's done
void imu_cal_start_compass();   // steps 2 and 3
void imu_cal_retry();           // compass: the circles again
void imu_cal_save();            // compass: keep the result (step 3)
void imu_cal_cancel();          // stop, keep what was saved
void imu_cal_clear_level();     // forget the saved level
void imu_cal_clear_compass();   // forget the saved compass calibration
void imu_cal_clear_all();       // both (e.g. the sensor's mounting changed)
void imu_cal_set_heading_offset(float deg);

// For the display overlay and the web page
struct ImuCalView {
    ImuCalState state;
    int   step;             // 1-3, 0 when idle
    const char* title;      // e.g. "Step 2 of 3: Turn two slow circles"
    const char* text;       // what to do
    const char* hint;       // e.g. "Turn more slowly" ("" if none)
    int   progress;         // whole calibration, 0-100
    int   level_pct;        // step 1, 0-100
    float turns;            // step 2: full turns so far
    int   sectors;          // step 2: 10° sectors with readings (of 36)
    uint8_t sector_hits[36];// readings in each sector (capped at 255)
    float angle_deg;        // step 2: where the latest reading is around the circle
    // Step 3
    float fit_err_pct;      // spread of the corrected readings around the circle
    float dev_before_deg;   // largest heading error the calibration removes
    float dev_after_deg;    // estimated largest error left
    const char* quality;    // "Good", "Fair", "Poor"
    // What's saved
    bool  level_saved;
    bool  compass_saved;
    float compass_err_pct;  // fit spread when it was saved
};
void imu_cal_view(ImuCalView* v);

// Swing readings (levelled field, uT) for the plots, and the fit
int  imu_cal_sample_count();
void imu_cal_sample(int i, float* x, float* y);
bool imu_cal_fit(float c[2], float W[2][2], float* radius);   // false if no fit yet

bool imu_cal_is_saved();    // a saved compass calibration is in use
bool imu_cal_level_saved(); // a saved level is in use
ImuCalState imu_cal_state();

// Web page (/imu-cal) and its JSON / commands
void imu_cal_register_routes(WebServer& server);

#endif // IMU_CALIBRATION_H
