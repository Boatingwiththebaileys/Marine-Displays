// imu_cal_screen.h — the IMU calibration steps on the display
//
// While a calibration is running (imu_calibration.h), a full-screen panel
// on LVGL's top layer shows the step, a picture of what to do, the
// instructions, hints, progress, and Cancel / Retry / Save buttons, so the
// helmsman can follow it without the web page. It covers the screens (and
// stops swipes) until the calibration is saved or cancelled.

#ifndef IMU_CAL_SCREEN_H
#define IMU_CAL_SCREEN_H

// From loop(): shows, updates (a few times a second) or removes the panel
void imu_cal_screen_update();

#endif // IMU_CAL_SCREEN_H
