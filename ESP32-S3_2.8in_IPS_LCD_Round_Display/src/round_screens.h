// round_screens.h — Single Value and Wind screens for the Round displays.
// Both sit over the gauge screen as an opaque layer, so the gauge's
// background, needles and icons are covered while they're shown.
#ifndef ROUND_SCREENS_H
#define ROUND_SCREENS_H

// Single Value: one large reading, using the screen's centre-value settings
// (path, font size and colour shared with Gauge + Value)
void round_number_create(int screen);    // 0-based
void round_number_destroy(int screen);
void round_number_update(int screen);
// Top-gauge alarm zone (1-4) holding v on a Single Value screen; 0 if none
int  round_number_zone(int screen, float v);

// Wind: apparent and true wind pointers on one dial, AWS in the middle,
// AWA and TWA underneath
void round_wind_create(int screen);
void round_wind_destroy(int screen);
void round_wind_update(int screen);

// Signal K paths the Wind screen reads
extern const char* const ROUND_WIND_PATHS[];
extern const int ROUND_WIND_PATH_COUNT;

#endif
