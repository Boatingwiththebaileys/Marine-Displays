#include "nmea2000_config.h"
#include "signalk_config.h"
#include "local_time.h"
#include "network_setup.h"
#include "screen_config_c_api.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include "esp_task_wdt.h"
#include <esp_heap_caps.h>
#include <map>
#include <set>
#include <vector>

extern "C" int ui_get_current_screen(void);

// STL allocator that places all nodes in PSRAM instead of iRAM.
template <typename T>
struct PsramStlAllocator {
    using value_type = T;
    PsramStlAllocator() = default;
    template <class U> PsramStlAllocator(const PsramStlAllocator<U>&) noexcept {}
    T* allocate(std::size_t n) {
        void* p = heap_caps_malloc(n * sizeof(T), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) throw std::bad_alloc();
        return static_cast<T*>(p);
    }
    void deallocate(T* p, std::size_t) noexcept { heap_caps_free(p); }
};
template <class T, class U>
bool operator==(const PsramStlAllocator<T>&, const PsramStlAllocator<U>&) { return true; }
template <class T, class U>
bool operator!=(const PsramStlAllocator<T>&, const PsramStlAllocator<U>&) { return false; }

template <typename K, typename V>
using PsramMap = std::map<K, V, std::less<K>,
    PsramStlAllocator<std::pair<const K, V>>>;

// Custom ArduinoJson allocator that uses PSRAM instead of internal RAM.
// Saves ~4 KB of iRAM on every SK WebSocket message parse.
struct PsramAllocator {
    void* allocate(size_t size) {
        return heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    void deallocate(void* ptr) {
        heap_caps_free(ptr);
    }
    void* reallocate(void* ptr, size_t new_size) {
        return heap_caps_realloc(ptr, new_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
};

// Global array to hold all sensor values (10 parameters)
float g_sensor_values[TOTAL_PARAMS] = {
    0,        // SCREEN1_RPM
    313.15,   // SCREEN1_COOLANT_TEMP
    0,        // SCREEN2_RPM
    50.0,     // SCREEN2_FUEL
    313.15,   // SCREEN3_COOLANT_TEMP
    373.15,   // SCREEN3_EXHAUST_TEMP
    50.0,     // SCREEN4_FUEL
    313.15,   // SCREEN4_COOLANT_TEMP
    2.0,      // SCREEN5_OIL_PRESSURE
    313.15    // SCREEN5_COOLANT_TEMP
};

// Mutex for thread-safe access to sensor variables
SemaphoreHandle_t sensor_mutex = NULL;

// Metadata storage for each parameter
String g_sensor_units[TOTAL_PARAMS];
String g_sensor_descriptions[TOTAL_PARAMS];

// Navigation globals for POSITION/COMPASS display types
volatile float g_nav_latitude  = NAN;
volatile uint32_t g_nav_pos_ms = 0;   // millis() when the position last arrived
volatile float g_nav_longitude = NAN;
char g_nav_datetime[32]        = {0};
char g_sk_datetime[32]         = {0};  // SK writes here; RTC sync reads it

// Extended storage for paths beyond the gauge array (number displays, dual displays)
// Uses PSRAM allocator to keep map nodes out of iRAM.
static PsramMap<String, float> extended_sensor_values;
static PsramMap<String, String> extended_sensor_units;
static PsramMap<String, String> extended_sensor_descriptions;
// When each path last arrived (millis), for screens that show "--" on old data
static PsramMap<String, uint32_t> sensor_rx_times;

// Milliseconds since the path last arrived; UINT32_MAX if it never has.
uint32_t get_sensor_age_ms_by_path(const String& path) {
    uint32_t age = UINT32_MAX;
    if (path.length() && sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = sensor_rx_times.find(path);
        if (it != sensor_rx_times.end()) age = millis() - it->second;
        xSemaphoreGive(sensor_mutex);
    }
    return age;
}

// Value if it arrived within max_age_ms, else NAN.
float get_fresh_value_by_path(const String& path, uint32_t max_age_ms) {
    if (get_sensor_age_ms_by_path(path) > max_age_ms) return NAN;
    return get_sensor_value_by_path(path);
}

// Path array for gauge parameter slots (loaded from NVS/SD config)
static String signalk_paths[TOTAL_PARAMS];

// Public enqueue wrapper — no-op in NMEA mode (no WebSocket)
void enqueue_signalk_message(const String &msg) { (void)msg; }

// When each gauge slot's value last arrived (millis() | 1; 0 = never)
static uint32_t g_sensor_rx_ms[TOTAL_PARAMS] = {0};

// Thread-safe getter for any sensor value
float get_sensor_value(int index) {
    if (index < 0 || index >= TOTAL_PARAMS) return 0;
    
    float val = 0;
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        val = g_sensor_values[index];
        xSemaphoreGive(sensor_mutex);
    }
    return val;
}

// Thread-safe setter for any sensor value
void set_sensor_value(int index, float value) {
    if (index < 0 || index >= TOTAL_PARAMS) return;
    
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        g_sensor_rx_ms[index] = millis() | 1;   // arrival time, even if unchanged
        float old = g_sensor_values[index];
        if (old != value) {
            g_sensor_values[index] = value;
        } else {
            // No change; keep as-is
        }
        xSemaphoreGive(sensor_mutex);
    }
}

// Metadata getters (thread-safe)
String get_sensor_unit(int index) {
    if (index < 0 || index >= TOTAL_PARAMS) return "";
    String unit = "";
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        unit = g_sensor_units[index];
        xSemaphoreGive(sensor_mutex);
    }
    return unit;
}

String get_sensor_description(int index) {
    if (index < 0 || index >= TOTAL_PARAMS) return "";
    String desc = "";
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        desc = g_sensor_descriptions[index];
        xSemaphoreGive(sensor_mutex);
    }
    return desc;
}

void set_sensor_metadata(int index, const char* unit, const char* description) {
    if (index < 0 || index >= TOTAL_PARAMS) return;
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        if (unit) g_sensor_units[index] = String(unit);
        if (description) g_sensor_descriptions[index] = String(description);
        xSemaphoreGive(sensor_mutex);
    }
}

// Get sensor value by path (for number and dual displays that may use non-gauge paths)
// ── Text values ─────────────────────────────────────────────────────────────
// Time / date from the display's clock (set from the network, UTC), shown in
// the time zone set on the Device page.
// want_time: "14:32", else "20 Nov 2026". Returns "--" until the clock is set.
static void clock_text(bool want_time, String& text, String& desc) {
    static const char* const MON[12] = {"Jan","Feb","Mar","Apr","May","Jun",
                                        "Jul","Aug","Sep","Oct","Nov","Dec"};
    int yr, mo, dy, hr, mn, sc;
    char zone[12];
    if (g_nav_datetime[0] == '\0' ||
        !local_time_from_utc(g_nav_datetime, yr, mo, dy, hr, mn, sc, zone, sizeof(zone))) {
        local_time_from_utc("2000-01-01T00:00:00", yr, mo, dy, hr, mn, sc, zone, sizeof(zone));
        text = "--";
        desc = String(want_time ? "Time (" : "Date (") + zone + ")";
        return;
    }
    char b[32];
    if (want_time) {
        snprintf(b, sizeof(b), "%02d:%02d", hr, mn);
        text = b;
        snprintf(b, sizeof(b), "%s  %d %s %d", zone, dy, MON[mo - 1], yr);
        desc = b;
    } else {
        snprintf(b, sizeof(b), "%d %s %d", dy, MON[mo - 1], yr);
        text = b;
        desc = String("Date (") + zone + ")";
    }
}

// True if this field is shown as text: the Time and Date fields, from the
// display's clock (set from PGN 126992 / 129029). desc: description to use.
bool get_sensor_text_by_path(const String& path, String& text, String& desc) {
    desc = "";
    if (path.length() == 0) return false;
    N2kField f = n2k_field_from_stored(path);
    if (f == N2K_GNSS_DATETIME) { clock_text(true,  text, desc); return true; }
    if (f == N2K_SYSTEM_TIME)   { clock_text(false, text, desc); return true; }
    return false;
}

// Wind angle off the bow as "45° P" / "45° S" ("0°" / "180°" dead ahead or
// astern), like the Wind screen. deg: any range (0-360 or ±180).
static void format_wind_side(float deg, String& text) {
    float a = fmodf(deg, 360.0f);
    if (a < 0) a += 360.0f;
    if (a > 180.0f) a -= 360.0f;                    // -180..180, port negative
    int v = (int)lroundf(fabsf(a));
    char b[16];
    if (v == 0 || v == 180) snprintf(b, sizeof(b), "%d\xc2\xb0", v);
    else snprintf(b, sizeof(b), "%d\xc2\xb0 %s", v, a > 0 ? "S" : "P");
    text = b;
}
float get_sensor_value_by_path(const String& path) {
    if (path.length() == 0) return NAN;
    
    // First check if it's in the gauge paths array
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        if (signalk_paths[i] == path) {
            return get_sensor_value(i);
        }
    }
    
    // Check extended storage
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = extended_sensor_values.find(path);
        float val = (it != extended_sensor_values.end()) ? it->second : NAN;
        xSemaphoreGive(sensor_mutex);
        return val;
    }
    
    return NAN;
}

// Wind angles (apparent / true, off the bow) for the Single, Dual and Quad
// Value screens. False if the field isn't one, or has no data.
bool wind_angle_text(const String& path, String& text) {
    N2kField f = n2k_field_from_stored(path);
    if (f != N2K_WIND_ANGLE_APPARENT && f != N2K_WIND_ANGLE_TRUE) return false;
    float deg = get_sensor_value_by_path(path);       // already degrees, 0-360
    if (isnan(deg)) return false;
    format_wind_side(deg, text);
    return true;
}

// Thread-safe setter by path (for NMEA 2000 route_value)
void set_sensor_value_by_path(const String& path, float value) {
    if (path.length() == 0) return;

    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        sensor_rx_times[path] = millis();
        xSemaphoreGive(sensor_mutex);
    }

    // Check gauge paths first
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        if (signalk_paths[i] == path) {
            set_sensor_value(i, value);
            return;
        }
    }

    // Store in extended map
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        extended_sensor_values[path] = value;
        xSemaphoreGive(sensor_mutex);
    }
}

void set_sensor_unit_by_path(const String& path, const String& unit) {
    if (path.length() == 0) return;
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        extended_sensor_units[path] = unit;
        xSemaphoreGive(sensor_mutex);
    }
}

void set_sensor_description_by_path(const String& path, const String& desc) {
    if (path.length() == 0) return;
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        extended_sensor_descriptions[path] = desc;
        xSemaphoreGive(sensor_mutex);
    }
}

// Get sensor unit by path
String get_sensor_unit_by_path(const String& path) {
    if (path.length() == 0) return "";
    
    // First check gauge paths
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        if (signalk_paths[i] == path) {
            return get_sensor_unit(i);
        }
    }
    
    // Check extended storage
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = extended_sensor_units.find(path);
        String unit = (it != extended_sensor_units.end()) ? it->second : "";
        xSemaphoreGive(sensor_mutex);
        return unit;
    }
    
    return "";
}

// Get sensor description by path
String get_sensor_description_by_path(const String& path) {
    if (path.length() == 0) return "";
    
    // First check gauge paths
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        if (signalk_paths[i] == path) {
            return get_sensor_description(i);
        }
    }
    
    // Check extended storage
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = extended_sensor_descriptions.find(path);
        String desc = (it != extended_sensor_descriptions.end()) ? it->second : "";
        xSemaphoreGive(sensor_mutex);
        return desc;
    }
    
    return "";
}

// -- Metadata stubs (no SignalK REST API in NMEA mode) --
// Metadata comes from NMEA 2000 PGN definitions, not fetched at runtime.
void fetch_all_metadata() { }

// Initialize mutex
void init_sensor_mutex() {
    if (sensor_mutex == NULL) {
        sensor_mutex = xSemaphoreCreateMutex();
    }
}

// -- SignalK WS stubs (no-ops in NMEA 2000 mode) --
// These are called from network_setup.cpp and main.cpp; kept as empty
// stubs so the rest of the codebase compiles unchanged.
void enable_signalk(const char*, const char*, const char*, uint16_t) { }
void disable_signalk() { }
bool is_signalk_ws_paused() { return false; }
void pause_signalk_ws() { }
void resume_signalk_ws() { }
void schedule_signalk_ws_resume() { }
volatile bool g_signalk_ws_resume_pending = false;

void subscribe_to_active_screen(int) { }
void refresh_signalk_subscriptions() {
    // Reload paths from config (needed so get_sensor_value_by_path works)
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        signalk_paths[i] = get_signalk_path_by_index(i);
    }
}

// ── No-data detection ───────────────────────────────────────────────────────
// Gauge needles hide and value screens show "--" when a path has sent nothing
// for data_timeout_sec (or never has), e.g. the engine is switched off.
uint16_t data_timeout_sec = DATA_TIMEOUT_DEFAULT_SEC;

// age_ms is UINT32_MAX when the path has never sent anything.
static bool no_data(uint32_t age_ms) {
    if (age_ms == UINT32_MAX) return true;
    return data_timeout_sec != 0 && age_ms > (uint32_t)data_timeout_sec * 1000UL;
}

// True when something last arrived at last_ms (millis(), 0 = never) is too
// old to show, by the same No data after rule as the value screens.
bool no_data_since(uint32_t last_ms) {
    return no_data(last_ms == 0 ? UINT32_MAX : millis() - last_ms);
}

float get_live_sensor_value(int index) {
    if (index < 0 || index >= TOTAL_PARAMS) return NAN;
    uint32_t t = 0;
    float val = NAN;
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        t = g_sensor_rx_ms[index];
        val = g_sensor_values[index];
        xSemaphoreGive(sensor_mutex);
    }
    if (no_data(t == 0 ? UINT32_MAX : millis() - t)) return NAN;
    return val;
}

float get_live_value_by_path(const String& path) {
    if (path.length() == 0) return NAN;
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        if (signalk_paths[i] == path) return get_live_sensor_value(i);
    }
    if (no_data(get_sensor_age_ms_by_path(path))) return NAN;
    return get_sensor_value_by_path(path);
}
