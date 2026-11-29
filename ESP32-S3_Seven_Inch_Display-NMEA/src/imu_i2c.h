// imu_i2c.h — I2C motion sensor (IMU) as a data source
//
// An Adafruit ICM-20948 (9-axis: accelerometer, gyro, magnetometer, plus a
// temperature sensor) on the board's I2C bus, or made-up demonstration data.
// Chosen on the Data Setup page ("I2C": None / ICM20948 / Demonstration) and
// connected again at start-up.
//
// The sensor shares the bus (GPIO8 SDA, GPIO9 SCL) with the touch controller
// and the IO expander. Those are only used from loop(), so the sensor is read
// from loop() too (imu_loop), never from another task.
//
// Each reading is a data field with a fixed ID from IMU_FIELD_FIRST, stored in
// the screen settings like the NMEA 2000 / 0183 fields, so it can be chosen in
// any field dropdown. IDs are saved in settings: never renumber them.

#ifndef IMU_I2C_H
#define IMU_I2C_H

#include <Arduino.h>

class WebServer;

enum ImuSource : uint8_t {
    IMU_SRC_NONE     = 0,
    IMU_SRC_ICM20948 = 1,
    IMU_SRC_DEMO     = 2,   // synthetic data, no sensor needed
};

void imu_begin();                 // at start-up: load the setting and connect
void imu_loop();                  // from loop(): read the sensor, reconnect if needed
void imu_apply(uint8_t source);   // save the setting and switch to it now

// How the sensor is mounted: which of its axes (as printed on the board)
// points to the bow, and which points up. Axis: 0 +X, 1 -X, 2 +Y, 3 -Y,
// 4 +Z, 5 -Z. The readings are turned into boat axes from it: X forward,
// Y to port, Z up (the accelerometer, gyro and magnetometer are all in the
// one chip, so one setting covers them). False if the two axes aren't at
// right angles. A change clears the calibration (imu_calibration.h).
bool imu_set_orientation(uint8_t fwd_axis, uint8_t up_axis);
uint8_t imu_source();
bool imu_active();                // a sensor is giving readings (ICM20948 found, or demonstration)

// ── Data fields ──────────────────────────────────────────────────────────
#define IMU_FIELD_FIRST 1200
#define IMU_FIELD_LAST  1299

struct ImuFieldInfo {
    uint16_t    id;
    const char* label;      // description shown on the displays
    const char* unit;       // SI unit (as n2k_field_unit())
    uint8_t     decimals;   // for format_display_value()
    const char* abbrev;     // short name for the Gauge + Value screen
};

int imu_field_count();
const ImuFieldInfo* imu_field_at(int i);
const ImuFieldInfo* imu_field_info(int id);      // nullptr if not an IMU field
inline bool imu_is_field_id(int id) { return imu_field_info(id) != nullptr; }
bool imu_decimals_for_label(const char* label, uint8_t* decimals);
const char* imu_abbrev_for_label(const char* label);
const char* imu_sensor_name();                   // for the dropdown group: "ICM20948"
int imu_angle_kind(int id);                      // DataAngleKind (nmea2000_config.h)
// G meter fields (G Load, G Load Max / Min): start the max and min again
// from the present reading (the Data Setup page's button)
void imu_g_reset();

// ── Data Setup page ──────────────────────────────────────────────────────
void imu_settings_html(String& html);            // the "I2C" section, with its script
void imu_register_routes(WebServer& server);     // /save-i2c, /i2c/status

#endif // IMU_I2C_H
