#pragma once

#include <stdbool.h>

// The alarm banner: red and white, flashing, across the top of whichever
// screen is up. With no buzzer on this board, it's how an alarm gets noticed.
// Several alarms take turns. Uses LVGL: call from loop().
//
// Each time round: alarm_banner_begin(), alarm_banner_add() for every alarm
// there is, then alarm_banner_show(). With none added, the banner goes away.
void alarm_banner_begin(void);

// id: what alarm_banner_tapped() returns when this one is tapped. -1 = it
// can't be dismissed; touches then go through the banner to the screen.
void alarm_banner_add(const char* text, int id);

// True while the banner is up
bool alarm_banner_show(void);

// The id of the alarm that was tapped since the last call, -1 = none
int alarm_banner_tapped(void);
