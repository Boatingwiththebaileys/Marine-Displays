#pragma once
// Wind screen for the 4.2" RLCD (black-and-white version of the 4" Square's)
#include <lvgl.h>
#include "screen_config.h"

void rlcd_wind_create(lv_obj_t* scr, const RlcdScreenConfig& cfg);
void rlcd_wind_update(const RlcdScreenConfig& cfg);
void rlcd_wind_reset();   // forget the screen's objects (screen being rebuilt)
