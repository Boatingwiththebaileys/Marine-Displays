#include "signalk_config.h"
#include "local_time.h"
#include "network_setup.h"
#include "screen_config_c_api.h"
#include "ais_display.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <WebSocketsClient.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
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
static PsramMap<String, String> extended_sensor_text;   // text values, e.g. navigation.state
// When each path last arrived (millis), for screens that show "--" on old data
static PsramMap<String, uint32_t> sensor_rx_times;

static void note_rx_time(const String& path) {
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        sensor_rx_times[path] = millis();
        xSemaphoreGive(sensor_mutex);
    }
}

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

// WiFi and HTTP client (static to this file)
static WebSocketsClient ws_client;
static String server_ip_str = "";
static uint16_t server_port_num = 0;
static String signalk_paths[TOTAL_PARAMS];  // Array of 10 paths
static TaskHandle_t signalk_task_handle = NULL;
static bool signalk_enabled = false;

// Set by HTTP handler (Core 1) before building/sending the config page.
// signalk_task (Core 0) sees this, disconnects the WS, and suspends reconnects
// until the flag is cleared on save — freeing the ~22KB WS receive buffer.
static volatile bool g_signalk_ws_paused = false;

// Set by resume_signalk_ws() to tell signalk_task to reconnect once iRAM > 18KB.
// signalk_task clears both this and g_signalk_ws_paused when the threshold is met.
static volatile bool g_signalk_ws_resume_when_ready = false;

// Connection health and reconnection/backoff state
static unsigned long last_message_time = 0;
static unsigned long current_backoff_ms = 2000; // start 2s
static const unsigned long RECONNECT_BASE_MS = 2000;
static const unsigned long RECONNECT_MAX_MS = 60000;
static const unsigned long MESSAGE_TIMEOUT_MS = 30000; // 30s without messages => reconnect (ping is every 15s, so 30s means 2 missed pongs)
static const unsigned long PING_INTERVAL_MS = 15000; // send periodic ping

// Forward declaration for active-screen path collection
static std::vector<String> get_active_screen_paths(int screen_1based);

// Outgoing message queue (simple ring buffer)
static SemaphoreHandle_t ws_queue_mutex = NULL;
static const int OUTGOING_QUEUE_SIZE = 8;
static String outgoing_queue[OUTGOING_QUEUE_SIZE];
static int queue_head = 0;
static int queue_tail = 0;
static int queue_count = 0;

static bool enqueue_outgoing(const String &msg) {
    if (ws_queue_mutex == NULL) return false;
    if (xSemaphoreTake(ws_queue_mutex, pdMS_TO_TICKS(100))) {
        if (queue_count >= OUTGOING_QUEUE_SIZE) {
            // Drop oldest to make room
            queue_head = (queue_head + 1) % OUTGOING_QUEUE_SIZE;
            queue_count--;
        }
        outgoing_queue[queue_tail] = msg;
        queue_tail = (queue_tail + 1) % OUTGOING_QUEUE_SIZE;
        queue_count++;
        xSemaphoreGive(ws_queue_mutex);
        return true;
    }
    return false;
}

static void flush_outgoing() {
    if (ws_queue_mutex == NULL) return;
    if (!ws_client.isConnected()) return;
    if (!xSemaphoreTake(ws_queue_mutex, pdMS_TO_TICKS(100))) return;
    while (queue_count > 0 && ws_client.isConnected()) {
        String &m = outgoing_queue[queue_head];
        ws_client.sendTXT(m);
        queue_head = (queue_head + 1) % OUTGOING_QUEUE_SIZE;
        queue_count--;
    }
    xSemaphoreGive(ws_queue_mutex);
}

// Public enqueue wrapper (declared in header)
void enqueue_signalk_message(const String &msg) {
    if (ws_queue_mutex == NULL) return;
    enqueue_outgoing(msg);
}

// Convert dot-delimited Signal K path to REST URL form
static String build_signalk_url(const String &path) {
    String cleaned = path;
    cleaned.trim();
    cleaned.replace(".", "/");
    return String("/signalk/v1/api/vessels/self/") + cleaned;
}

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

// True if this path's value is text rather than a number (e.g. navigation.state
// "motoring", steering.autopilot.state "auto"). desc: description to use
// instead of the server's, or "" to keep it.
bool get_sensor_text_by_path(const String& path, String& text, String& desc) {
    desc = "";
    if (path.length() == 0) return false;
    if (path == "navigation.datetime") { clock_text(true, text, desc); return true; }
    bool found = false;
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = extended_sensor_text.find(path);
        if (it != extended_sensor_text.end()) { text = it->second; found = true; }
        xSemaphoreGive(sensor_mutex);
    }
    return found;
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
// Value screens. False if the path isn't one, or has no data.
bool wind_angle_text(const String& path, String& text) {
    if (path != "environment.wind.angleApparent" && path != "environment.wind.angleTrueWater" &&
        path != "environment.wind.angleTrueGround") return false;
    float rad = get_sensor_value_by_path(path);
    if (isnan(rad)) return false;
    format_wind_side(rad * 180.0f / (float)M_PI, text);
    return true;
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

// Fetch metadata from SignalK REST API for a specific path
static void fetch_metadata_for_path(int index, const String &path) {
    if (path.length() == 0) return;
    
    // Convert dots to slashes for REST API path
    String rest_path = path;
    rest_path.replace(".", "/");
    
    HTTPClient http;
    String url = "http://" + server_ip_str + ":" + String(server_port_num) + "/signalk/v1/api/vessels/self/" + rest_path;
    
    esp_task_wdt_reset(); // prevent WDT during HTTP fetch
    http.begin(url);
    http.setTimeout(1500); // 1.5s — fast LAN; long enough for SK, short enough to avoid WDT
    int httpCode = http.GET();
    
    if (httpCode == HTTP_CODE_OK) {
        String payload = http.getString();
        
        BasicJsonDocument<PsramAllocator> doc(2048);
        DeserializationError err = deserializeJson(doc, payload);
        
        if (!err) {
            // Check for meta field
            if (doc.containsKey("meta")) {
                JsonObject meta = doc["meta"].as<JsonObject>();
                const char* unit = nullptr;
                const char* description = nullptr;
                
                if (meta.containsKey("units")) {
                    unit = meta["units"];
                }
                if (meta.containsKey("description")) {
                    description = meta["description"];
                }
                // Signal K's displayName is the name meant for gauges; use it
                // when set, otherwise fall back to the path's description
                const char* display_name = meta["displayName"] | "";
                if (display_name[0]) description = display_name;
                
                if (unit || description) {
                    set_sensor_metadata(index, unit, description);
                }
            } else {
            }
        } else {
            Serial.printf("[SIGNALK] JSON parse error for %s: %s\n", path.c_str(), err.c_str());
        }
    } else {
        Serial.printf("[SIGNALK] HTTP GET failed for %s: code %d\n", path.c_str(), httpCode);
    }
    
    http.end();
}

// Fetch metadata for all configured paths (gauges, number displays, dual displays)
void fetch_all_metadata() {
    // Fetch for gauge paths (stored by index)
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        if (signalk_paths[i].length() > 0) {
            esp_task_wdt_reset(); // prevent WDT across multi-path loop
            fetch_metadata_for_path(i, signalk_paths[i]);
            vTaskDelay(pdMS_TO_TICKS(50)); // Small delay between requests
        }
    }
    
    // Fetch for additional paths (number and dual displays) not in gauge slots
    std::vector<String> all_paths = get_all_signalk_paths();
    for (const String& path : all_paths) {
        if (path.length() == 0) continue;
        
        // Skip if already in gauge paths
        bool in_gauge = false;
        for (int i = 0; i < TOTAL_PARAMS; i++) {
            if (signalk_paths[i] == path) {
                in_gauge = true;
                break;
            }
        }
        
        if (!in_gauge) {
            // Fetch metadata and store in extended map
            String api_path = path;
            api_path.replace('.', '/');
            String url = "http://" + server_ip_str + ":" + String(server_port_num) + 
                         "/signalk/v1/api/vessels/self/" + api_path;
            
            esp_task_wdt_reset(); // prevent WDT across multi-path loop
            HTTPClient http;
            http.setTimeout(1500);
            http.begin(url);
            int httpCode = http.GET();
            
            if (httpCode == 200) {
                String payload = http.getString();
                BasicJsonDocument<PsramAllocator> doc(2048);
                DeserializationError err = deserializeJson(doc, payload);
                
                if (!err && doc.containsKey("meta")) {
                    JsonObject meta = doc["meta"].as<JsonObject>();
                    String unit = meta.containsKey("units") ? String(meta["units"].as<const char*>()) : String("");
                    // displayName when set, otherwise the path's description
                    String description = meta["displayName"] | "";
                    if (description.length() == 0) description = meta["description"] | "";
                    
                    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
                        if (unit.length() > 0) extended_sensor_units[path] = unit;
                        if (description.length() > 0) extended_sensor_descriptions[path] = description;
                        xSemaphoreGive(sensor_mutex);
                    }
                }
            }
            http.end();
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

// Initialize mutex
void init_sensor_mutex() {
    if (sensor_mutex == NULL) {
        sensor_mutex = xSemaphoreCreateMutex();
    }
}

// Our own vessel's context from the server's hello, e.g.
// "vessels.urn:mrn:imo:mmsi:232042610". Updates with any other context are
// other vessels (AIS) and must not touch our own values.
static String g_sk_self_ctx;

// While an AIS screen is showing, also subscribe to other vessels' position,
// course, speed and name ("" path). Only once our own context is known, so
// their updates can be told apart from ours. minPeriod keeps a busy area to
// one update per value per vessel every 2 s.
static void enqueue_ais_subscription(int screen_1based) {
    if (g_sk_self_ctx.length() == 0) return;
    int s = screen_1based - 1;
    if (s < 0 || s >= NUM_SCREENS || screen_configs[s].display_type != DISPLAY_TYPE_AIS) return;
    enqueue_outgoing(String("{\"context\":\"vessels.*\",\"subscribe\":["
        "{\"path\":\"\",\"period\":0},"
        "{\"path\":\"navigation.position\",\"period\":0,\"minPeriod\":2000},"
        "{\"path\":\"navigation.courseOverGroundTrue\",\"period\":0,\"minPeriod\":2000},"
        "{\"path\":\"navigation.speedOverGround\",\"period\":0,\"minPeriod\":2000}]}"));
}

// An update for another vessel: pass what the AIS plot uses to it
static void route_ais_delta(const char* ctx, JsonArray updates) {
    for (JsonVariant update : updates) {
        for (JsonVariant val : update["values"].as<JsonArray>()) {
            const char* path = val["path"] | (const char*)NULL;
            if (!path) continue;
            JsonVariant v = val["value"];
            if (path[0] == '\0') {                       // vessel details
                if (v.is<JsonObject>()) ais_sk_name(ctx, v["name"] | "", v["mmsi"] | "");
            } else if (strcmp(path, "navigation.position") == 0) {
                if (v["latitude"].is<double>() && v["longitude"].is<double>())
                    ais_sk_position(ctx, v["latitude"].as<double>(), v["longitude"].as<double>());
            } else if (strcmp(path, "navigation.courseOverGroundTrue") == 0) {
                if (v.is<double>()) ais_sk_cog(ctx, v.as<double>());
            } else if (strcmp(path, "navigation.speedOverGround") == 0) {
                if (v.is<double>()) ais_sk_sog(ctx, v.as<double>());
            }
        }
    }
}

// WebSocket event handler
static void wsEvent(WStype_t type, uint8_t * payload, size_t length) {
    if (type == WStype_CONNECTED) {
        Serial.println("Signal K: WebSocket connected");
        last_message_time = millis();
        // reset backoff on successful connect
        current_backoff_ms = RECONNECT_BASE_MS;
        ws_client.setReconnectInterval(RECONNECT_BASE_MS);
        // Subscribe only to paths for the active screen (+ background graph screens)
        // Manual string build avoids DynamicJsonDocument's 2048B iRAM alloc in the WS connect handler.
        int active_scr = ui_get_current_screen();  // 1-based
        std::vector<String> all_conn_paths = get_active_screen_paths(active_scr);
        String out = "{\"context\":\"vessels.self\",\"subscribe\":[";
        bool first_conn = true;
        for (const String& p : all_conn_paths) {
            if (p.length() > 0) {
                if (!first_conn) out += ",";
                out += "{\"path\":\"";
                out += p;
                out += "\",\"period\":0}";
                first_conn = false;
            }
        }
        out += "]}";
        ws_client.sendTXT(out);
        // flush any queued outgoing messages (resubscribe, etc)
        flush_outgoing();
        
        // Fetch metadata for all configured paths via REST API
        fetch_all_metadata();
        
        return;
    }

    if (type == WStype_TEXT) {
        last_message_time = millis();
        String msg = String((char*)payload, length);
        
        // Parse incoming JSON in PSRAM to avoid ~4 KB iRAM allocation per message
        BasicJsonDocument<PsramAllocator> doc(4096);
        DeserializationError err = deserializeJson(doc, msg);
        if (err) {
            Serial.printf("[SIGNALK] JSON parse error: %s\n", err.c_str());
            return;
        }

        // Server hello: note our own context, then add the AIS subscription
        if (doc["self"].is<const char*>() && !doc["updates"].is<JsonArray>()) {
            g_sk_self_ctx = doc["self"].as<const char*>();
            enqueue_ais_subscription(ui_get_current_screen());
            return;
        }

        // Another vessel's update (AIS) goes to the AIS plot only
        const char* ctx = doc["context"] | "";
        if (ctx[0] && g_sk_self_ctx.length() && strcmp(ctx, "vessels.self") != 0 &&
            !g_sk_self_ctx.equals(ctx)) {
            if (doc["updates"].is<JsonArray>()) route_ais_delta(ctx, doc["updates"].as<JsonArray>());
            return;
        }

        if (doc.containsKey("updates")) {
            JsonArray updates = doc["updates"].as<JsonArray>();
            for (JsonVariant update : updates) {
                if (!update.containsKey("values")) continue;
                JsonArray values = update["values"].as<JsonArray>();
                for (JsonVariant val : values) {
                    if (!val.containsKey("path") || !val.containsKey("value")) continue;
                    const char* path = val["path"];
                    if (!path || path[0] == '\0') continue;   // vessel details (name etc.), not a value

                    // navigation.position arrives as a JSON object {latitude,longitude}
                    if (strcmp(path, "navigation.position") == 0) {
                        if (val["value"].is<JsonObject>()) {
                            JsonObject pos = val["value"].as<JsonObject>();
                            if (pos.containsKey("latitude"))  { g_nav_latitude = pos["latitude"].as<float>(); g_nav_pos_ms = millis(); }
                            if (pos.containsKey("longitude")) g_nav_longitude = pos["longitude"].as<float>();
                        }
                        continue;
                    }
                    // navigation.datetime arrives as an ISO-8601 string
                    if (strcmp(path, "navigation.datetime") == 0) {
                        const char* dt = val["value"].as<const char*>();
                        if (dt) { strncpy(g_sk_datetime, dt, 31); g_sk_datetime[31] = '\0'; }
                        continue;
                    }

                    // environment.current arrives as an object {setTrue, setMagnetic, drift}:
                    // store each part as its own path (e.g. environment.current.drift)
                    if (val["value"].is<JsonObject>()) {
                        JsonObject obj = val["value"].as<JsonObject>();
                        for (JsonPair kv : obj) {
                            if (!kv.value().is<float>()) continue;
                            String sub = String(path) + "." + kv.key().c_str();
                            if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
                                extended_sensor_values[sub] = kv.value().as<float>();
                                xSemaphoreGive(sensor_mutex);
                            }
                            note_rx_time(sub);
                        }
                        continue;
                    }

                    // Text values (e.g. navigation.state "motoring") are kept as text
                    if (val["value"].is<const char*>()) {
                        const char* sv = val["value"].as<const char*>();
                        if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
                            extended_sensor_text[String(path)] = String(sv ? sv : "");
                            xSemaphoreGive(sensor_mutex);
                        }
                        note_rx_time(String(path));
                        continue;
                    }

                    float value = val["value"].as<float>();
                    note_rx_time(String(path));

                    // Check if this path matches any gauge path
                    bool found_in_gauge = false;
                    for (int i = 0; i < TOTAL_PARAMS; i++) {
                        if (signalk_paths[i].length() > 0 && signalk_paths[i].equals(path)) {
                            set_sensor_value(i, value);
                            found_in_gauge = true;
                            // Don't break - continue to update ALL matching path indices
                        }
                    }
                    
                    // If not in gauge paths, store in extended map (for number/dual displays)
                    if (!found_in_gauge && sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
                        extended_sensor_values[String(path)] = value;
                        xSemaphoreGive(sensor_mutex);
                    }
                }
            }
        }
    }
    if (type == WStype_PONG) {
        last_message_time = millis();
    }

    if (type == WStype_DISCONNECTED || type == WStype_ERROR) {
        // The library reconnects by itself from ws_client.loop(); we only
        // stretch its retry interval so a struggling server isn't hammered.
        Serial.printf("[SK] WebSocket %s (%.*s) — retry in %lus (WiFi %d dBm, iRAM=%u)\n",
                      type == WStype_ERROR ? "error" : "disconnected",
                      (int)length, payload ? (const char*)payload : "", current_backoff_ms / 1000,
                      (int)WiFi.RSSI(), heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        ws_client.setReconnectInterval(current_backoff_ms);
        current_backoff_ms = min(current_backoff_ms * 2, RECONNECT_MAX_MS);
    }
}

// Helper: begin WS connection
static void ws_begin_connection() {
    // subscribe=none prevents server from firehosing all data on connect
    ws_client.begin(server_ip_str.c_str(), server_port_num, "/signalk/v1/stream?subscribe=none");
    ws_client.onEvent(wsEvent);
}

// FreeRTOS task for Signal K updates (runs on core 0)
// FreeRTOS task for Signal K WebSocket updates (runs on core 0)
static void signalk_task(void *parameter) {
    Serial.println("Signal K task started (WebSocket)");
    bool paused_closed = false;
    bool last_status_conn = false;
    unsigned long last_status_log = 0;
    vTaskDelay(pdMS_TO_TICKS(500));

    while (signalk_enabled) {
        // Config UI pause. disconnect() also closes a connection that is still
        // mid-handshake (isConnected() is only true once fully connected).
        if (g_signalk_ws_paused) {
            if (!paused_closed) {
                ws_client.disconnect();
                paused_closed = true;
                current_backoff_ms = RECONNECT_BASE_MS;
                ws_client.setReconnectInterval(RECONNECT_BASE_MS);
                Serial.println("[SK] Config UI active - WS disconnected to free iRAM");
            }
            if (g_signalk_ws_resume_when_ready) {
                g_signalk_ws_resume_when_ready = false;
                g_signalk_ws_paused = false;
                Serial.println("[SK] WS unpaused, reconnecting");
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        paused_closed = false;

        // ws_client.loop() handles reconnecting by itself (setReconnectInterval).
        // Never call ws_client.begin() again here: begin() drops the library's
        // socket pointer without closing it, so calling it while a connection
        // is still being set up leaks that socket and its iRAM buffers, and
        // restarts the handshake before it can finish.
        //
        // CRITICAL: ws_client.loop() may fire wsEvent() which sets
        // last_message_time = millis(). We MUST sample `now` AFTER loop()
        // so that `now - last_message_time` doesn't underflow to ~4 billion.
        ws_client.loop();
        flush_outgoing();

        unsigned long now = millis();

        // Status line on every change, and once a minute, so logs show
        // whether Signal K is actually connected.
        bool conn_now = ws_client.isConnected();
        if (conn_now != last_status_conn || now - last_status_log >= 60000) {
            Serial.printf("[SK] status: %s, WiFi %d dBm, iRAM=%u largest=%u min=%u\n",
                          conn_now ? "connected" : "not connected",
                          (int)WiFi.RSSI(), heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                          heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                          heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
            last_status_conn = conn_now;
            last_status_log = now;
        }

        if (conn_now) {
            if (now - last_message_time >= PING_INTERVAL_MS) {
                ws_client.sendPing();
            }
            if (now - last_message_time >= MESSAGE_TIMEOUT_MS) {
                Serial.println("Signal K: connection idle timeout, forcing disconnect");
                ws_client.disconnect();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    Serial.println("Signal K task ended");
    vTaskDelete(NULL);
}

// Enable Signal K with WiFi credentials
void enable_signalk(const char* ssid, const char* password, const char* server_ip, uint16_t server_port) {
    if (signalk_enabled) {
        Serial.println("Signal K already enabled");
        return;
    }
    
    signalk_enabled = true;
    server_ip_str = server_ip;
    server_port_num = server_port;
    
    // Get all paths from configuration including gauges, number displays, and dual displays
    std::vector<String> all_paths = get_all_signalk_paths();
    
    // First, load the traditional gauge paths into signalk_paths array
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        signalk_paths[i] = get_signalk_path_by_index(i);
    }
    
    // Initialize mutex first
    init_sensor_mutex();
    // create ws queue mutex
    if (ws_queue_mutex == NULL) {
        ws_queue_mutex = xSemaphoreCreateMutex();
    }
    
    // WiFi should already be connected from setup_sensESP()
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("Signal K: WiFi not connected, aborting");
        signalk_enabled = false;
        return;
    }

    Serial.println("Signal K: Starting WebSocket client...");
    ws_client.setReconnectInterval(RECONNECT_BASE_MS);
    ws_begin_connection();   // once only — loop() reconnects from here on

    // Create task to pump connection loop
    xTaskCreatePinnedToCore(signalk_task, "SignalKWS", 8192, NULL, 3, &signalk_task_handle, 0);

    Serial.println("Signal K task created successfully");
    Serial.flush();
}

// Disable Signal K
void disable_signalk() {
    signalk_enabled = false;
    if (signalk_task_handle != NULL) {
        vTaskDelete(signalk_task_handle);
        signalk_task_handle = NULL;
    }
    ws_client.disconnect();
    Serial.println("Signal K disabled");
}

// Returns true if the WS is currently paused.
bool is_signalk_ws_paused() {
    return g_signalk_ws_paused;
}

// Pause the WebSocket connection while the config UI is open.
// Sets the pause flag and yields 300ms so signalk_task (Core 0) sees it,
// calls ws_client.disconnect(), and the ~22KB WS receive buffer is freed
// before the HTTP handler builds and sends the large config page.
void pause_signalk_ws() {
    if (!signalk_enabled) return;
    // Cancel any pending or in-flight resume so the signalk_task doesn't
    // unpause itself while we're serving config fragments.
    g_signalk_ws_resume_when_ready = false;
    g_signalk_ws_resume_pending = false;

    if (g_signalk_ws_paused) {
        // Already paused — WS is disconnected and buffers are freed.
        // Skip the 300ms wait; just print current iRAM for diagnostics.
        Serial.printf("[SK] WS already paused, iRAM now %u B\n",
                      heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        return;
    }
    g_signalk_ws_paused = true;
    // 6 × 50ms = 300ms: task runs every 10ms so it sees the flag in <10ms;
    // remaining 290ms is for lwIP to actually free the TCP socket buffers.
    for (int i = 0; i < 6; i++) {
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_task_wdt_reset();
    }
    Serial.printf("[SK] WS paused for config UI, iRAM now %u B\n",
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

// Set when handle_save_gauges() wants WS resumed but LVGL apply is still pending.
// The main loop calls resume_signalk_ws() after apply_all_screen_visuals() completes.
volatile bool g_signalk_ws_resume_pending = false;


// Resume the WebSocket connection after the config save completes.
// Keeps g_signalk_ws_paused=true and sets g_signalk_ws_resume_when_ready so the
// signalk_task will reconnect once iRAM > 18KB (lwIP TIME_WAIT PCBs have cleared).
void resume_signalk_ws() {
    if (!signalk_enabled) return;
    g_signalk_ws_resume_pending = false;
    // Keep paused — signalk_task will clear the pause once iRAM recovers
    g_signalk_ws_resume_when_ready = true;
    Serial.println("[SK] WS resume requested - waiting for iRAM > 18KB before reconnecting");
}

// Schedule a WS resume to happen after the next apply_all_screen_visuals() completes.
// Call this from HTTP handlers instead of resume_signalk_ws() directly, so that
// LVGL image SD reads happen while iRAM is still free (WS still paused).
void schedule_signalk_ws_resume() {
    if (!signalk_enabled) return;
    g_signalk_ws_resume_pending = true;
    Serial.println("[SK] WS resume deferred until after screen rebuild");
}

// Helper: collect paths for active screen + background graph screens
static std::vector<String> get_active_screen_paths(int screen_1based) {
    std::set<String> seen_paths;
    std::vector<String> result;
    int active_idx = screen_1based - 1;
    if (active_idx < 0) active_idx = 0;

    auto merge = [&](const std::vector<String>& src) {
        for (const String& p : src) {
            if (p.length() > 0 && seen_paths.find(p) == seen_paths.end()) {
                seen_paths.insert(p);
                result.push_back(p);
            }
        }
    };

    // Active screen paths
    merge(get_signalk_paths_for_screen(active_idx));

    // Background graph screens still need data collection, and the anchor
    // alarm works from any screen, so it always needs the position
    for (int s = 0; s < NUM_SCREENS; s++) {
        if (s == active_idx) continue;
        if (screen_configs[s].display_type == DISPLAY_TYPE_GRAPH) {
            merge(get_signalk_paths_for_screen(s));
        }
        if (screen_configs[s].display_type == DISPLAY_TYPE_ANCHOR) {
            merge(std::vector<String>{ String("navigation.position") });
        }
    }
    return result;
}

// Subscribe to only the given screen's paths (+ background graph screens)
void subscribe_to_active_screen(int screen_1based) {
    std::vector<String> paths = get_active_screen_paths(screen_1based);

    // First unsubscribe from everything
    String unsub = "{\"context\":\"*\",\"unsubscribe\":[{\"path\":\"*\"}]}";
    enqueue_outgoing(unsub);

    // Then subscribe to only what we need
    String out = "{\"context\":\"vessels.self\",\"subscribe\":[";
    bool first = true;
    for (const String& p : paths) {
        if (!first) out += ",";
        out += "{\"path\":\"";
        out += p;
        out += "\",\"period\":0}";
        first = false;
    }
    out += "]}";
    enqueue_outgoing(out);
    enqueue_ais_subscription(screen_1based);
    Serial.printf("[SK] Subscribed to %d paths for screen %d\n", (int)paths.size(), screen_1based);
}

// Rebuild the subscription list from current configuration and (re)send it
// over the active WebSocket connection if connected. If the WS is not
// connected, the updated paths will be used when connection is (re)established.
void refresh_signalk_subscriptions() {
    // Reload gauge paths from configuration
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        signalk_paths[i] = get_signalk_path_by_index(i);
    }

    // Subscribe to active screen paths (not all paths)
    int active = ui_get_current_screen();
    std::vector<String> all_paths = get_active_screen_paths(active);

    // Build subscription JSON manually to avoid DynamicJsonDocument allocating
    // 2048 bytes from internal iRAM on every save. DynamicJsonDocument uses malloc()
    // which draws from the internal heap; on a device with ~10 KB iRAM headroom this
    // fragments the heap and leaves the SDMMC DMA layer without a contiguous block.
    // Manual string building uses PSRAM-backed Arduino String objects instead.
    // Unsubscribe first, then subscribe to active paths only.
    String unsub = "{\"context\":\"*\",\"unsubscribe\":[{\"path\":\"*\"}]}";
    enqueue_outgoing(unsub);

    String out = "{\"context\":\"vessels.self\",\"subscribe\":[";
    bool first = true;
    for (const String& path : all_paths) {
        if (path.length() > 0) {
            if (!first) out += ",";
            out += "{\"path\":\"";
            out += path;
            out += "\",\"period\":0}";
            first = false;
        }
    }
    out += "]}";

    // Always queue — never call ws_client.sendTXT() directly here.
    // refresh_signalk_subscriptions() may be called from Core 1 (HTTP handler)
    // while signalk_task on Core 0 is inside ws_client.loop(). Calling sendTXT()
    // from two cores simultaneously is an unprotected race that crashes the device.
    // flush_outgoing() inside signalk_task will drain the queue safely from Core 0.
    enqueue_outgoing(out);
    enqueue_ais_subscription(active);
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
