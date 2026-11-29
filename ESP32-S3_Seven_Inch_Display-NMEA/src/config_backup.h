// config_backup.h — save the whole configuration to a JSON file and load it back
//
// The Backup page (/backup) downloads every setting as one human-readable
// JSON file (/config/export), and uploads such a file to check it or load it
// (/config/import?mode=check|load).
//
// Loading checks every value (type, range, format) before anything is saved.
// A value that fails is listed in the report and left as it is on the display;
// the rest are saved. A file that isn't valid JSON, or isn't one of these
// files, is refused as a whole. Settings are written straight to storage (SD
// card and NVS), not to the running display, and the display then restarts
// to take them up.
//
// What's in the file: device settings, WiFi and Signal K, the NMEA 2000,
// NMEA 0183 and I2C sources, needle styles, and every screen's settings,
// labels and gauge paths. Left out: IMU and attitude calibrations and the
// anchor position (they belong to how this display is fitted on this boat),
// and the WiFi password unless asked for.

#ifndef CONFIG_BACKUP_H
#define CONFIG_BACKUP_H

#include <Arduino.h>

class WebServer;

// Adds /backup, /config/export and /config/import
void config_backup_register_routes(WebServer& server);

// From loop(): restarts the display after a load (once the reply has gone)
void config_backup_loop();

#endif // CONFIG_BACKUP_H
