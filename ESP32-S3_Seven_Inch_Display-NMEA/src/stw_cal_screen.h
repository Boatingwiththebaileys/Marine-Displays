// stw_cal_screen.h — the water speed calibration on the display
//
// A full-screen panel on LVGL's top layer with a graph of sensor speed against
// actual speed. Points are added by tapping the graph and moved by dragging
// them or with the - / + buttons. While an automatic calibration is running
// (stw_calibration.h), the same panel shows its steps instead, whether it was
// started here or from the web page.

#ifndef STW_CAL_SCREEN_H
#define STW_CAL_SCREEN_H

void stw_cal_screen_open();     // from the Settings screen
void stw_cal_screen_update();   // from loop(): shows, updates or removes the panel

#endif // STW_CAL_SCREEN_H
