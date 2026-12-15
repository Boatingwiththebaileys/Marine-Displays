#include "signalk_config.h"
#include "round_screens.h"
#include "network_setup.h"
#include "screen_config_c_api.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <WebSocketsClient.h>
#include <HTTPClient.h>
#include <vector>
#include <ArduinoJson.h>
#include <esp_system.h>
#include <map>

extern "C" int ui_get_current_screen(void);

// Extended sensor storage for paths beyond the 10 gauge slots
static std::map<String, float> extended_sensor_values;
// Text values (e.g. navigation.state "motoring"), shown by Single Value
static std::map<String, String> extended_sensor_text;
float get_sensor_value_by_path(const String& path);

// When each path last arrived (millis), so old data shows as missing
static std::map<String, uint32_t> sensor_rx_times;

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
static std::map<String, String> extended_sensor_units;
static std::map<String, String> extended_sensor_descriptions;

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

// WiFi and HTTP client (static to this file)
static WebSocketsClient ws_client;
static String server_ip_str = "";
static uint16_t server_port_num = 0;
static String signalk_paths[TOTAL_PARAMS];  // Array of 10 paths
static TaskHandle_t signalk_task_handle = NULL;
static bool signalk_enabled = false;

// Connection health and reconnection/backoff state
static unsigned long last_message_time = 0;
static unsigned long last_reconnect_attempt = 0;
static unsigned long next_reconnect_at = 0;
static unsigned long current_backoff_ms = 2000; // start 2s
static const unsigned long RECONNECT_BASE_MS = 2000;
static const unsigned long RECONNECT_MAX_MS = 60000;
static const unsigned long MESSAGE_TIMEOUT_MS = 30000; // 30s without messages => reconnect
static const unsigned long PING_INTERVAL_MS = 15000; // send periodic ping
static const int SK_SUBSCRIBE_PERIOD_MS = 200; // request 5Hz updates from server

// Subscribe message for one screen (0-based): its gauge paths, plus the
// centre value (Gauge + Value, Single Value) or the wind data (Wind).
// Single Value and Wind screens don't show the gauges, so their gauge paths
// aren't subscribed (and their gauge alarms can't go off).
static String screen_subscribe_msg(int idx) {
    String out = "{\"context\":\"vessels.self\",\"subscribe\":[";
    bool first = true;
    auto add = [&](const char* p) {
        if (!p || !p[0]) return;
        if (!first) out += ",";
        out += "{\"path\":\"";
        out += p;
        out += "\",\"period\":";
        out += String(SK_SUBSCRIBE_PERIOD_MS);
        out += "}";
        first = false;
    };
    int t = (idx >= 0 && idx < NUM_SCREENS) ? screen_configs[idx].display_type : DISPLAY_TYPE_GAUGE;
    if (t != DISPLAY_TYPE_NUMBER && t != DISPLAY_TYPE_WIND) {
        int base = idx * PARAMS_PER_SCREEN;
        for (int i = base; i < base + PARAMS_PER_SCREEN && i < TOTAL_PARAMS; i++)
            add(signalk_paths[i].c_str());
    }
    if (t == DISPLAY_TYPE_GAUGE_NUMBER || t == DISPLAY_TYPE_NUMBER)
        add(screen_configs[idx].gauge_num_center_path);
    if (t == DISPLAY_TYPE_WIND)
        for (int i = 0; i < ROUND_WIND_PATH_COUNT; i++) add(ROUND_WIND_PATHS[i]);
    out += "]}";
    return out;
}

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

// Initialize mutex
void init_sensor_mutex() {
    if (sensor_mutex == NULL) {
        sensor_mutex = xSemaphoreCreateMutex();
    }
}

// By-path lookup: check fixed gauge paths first, then extended storage
float get_sensor_value_by_path(const String& path) {
    if (path.length() == 0) return NAN;
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        if (signalk_paths[i] == path) {
            return get_sensor_value(i);
        }
    }
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = extended_sensor_values.find(path);
        float val = (it != extended_sensor_values.end()) ? it->second : NAN;
        xSemaphoreGive(sensor_mutex);
        return val;
    }
    return NAN;
}

String get_sensor_unit_by_path(const String& path) {
    if (path.length() == 0) return "";
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = extended_sensor_units.find(path);
        String unit = (it != extended_sensor_units.end()) ? it->second : "";
        xSemaphoreGive(sensor_mutex);
        return unit;
    }
    return "";
}

String get_sensor_description_by_path(const String& path) {
    if (path.length() == 0) return "";
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = extended_sensor_descriptions.find(path);
        String desc = (it != extended_sensor_descriptions.end()) ? it->second : "";
        xSemaphoreGive(sensor_mutex);
        return desc;
    }
    return "";
}

// WebSocket event handler
static void wsEvent(WStype_t type, uint8_t * payload, size_t length) {
    if (type == WStype_CONNECTED) {
        Serial.println("Signal K: WebSocket connected");
        last_message_time = millis();
        // reset backoff on successful connect
        current_backoff_ms = RECONNECT_BASE_MS;
        ws_client.setReconnectInterval(RECONNECT_BASE_MS);

        // Subscribe ONLY to the active screen's paths
        int active_scr = ui_get_current_screen();
        if (active_scr < 1) active_scr = 1;
        int idx = active_scr - 1;
        int base = idx * PARAMS_PER_SCREEN;

        String out = screen_subscribe_msg(idx);
        ws_client.sendTXT(out);
        Serial.printf("[SK] Subscribed to screen %d paths on connect\n", active_scr);
        // flush any queued outgoing messages (resubscribe, etc)
        flush_outgoing();
        return;
    }

    if (type == WStype_TEXT) {
        last_message_time = millis();
        String msg = String((char*)payload, length);
        // Parse incoming JSON and look for updates->values
        DynamicJsonDocument doc(4096);
        DeserializationError err = deserializeJson(doc, msg);
        if (err) return;

        if (doc.containsKey("updates")) {
            JsonArray updates = doc["updates"].as<JsonArray>();
            for (JsonVariant update : updates) {
                if (!update.containsKey("values")) continue;
                JsonArray values = update["values"].as<JsonArray>();
                for (JsonVariant val : values) {
                    if (!val.containsKey("path") || !val.containsKey("value")) continue;
                    const char* path = val["path"];
                    // Text values are kept as text, not read as 0
                    if (val["value"].is<const char*>()) {
                        const char* sv = val["value"].as<const char*>();
                        if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
                            extended_sensor_text[String(path)] = String(sv ? sv : "");
                            xSemaphoreGive(sensor_mutex);
                        }
                        note_rx_time(String(path));
                        continue;
                    }
                    if (!val["value"].is<float>() && !val["value"].is<int>() && !val["value"].is<bool>() && !val["value"].isNull())
                        continue;               // objects (positions etc.) aren't single values
                    float value = val["value"].as<float>();
                    note_rx_time(String(path));
                    bool matched_fixed = false;
                    for (int i = 0; i < TOTAL_PARAMS; i++) {
                        if (signalk_paths[i].length() > 0 && signalk_paths[i].equals(path)) {
                            set_sensor_value(i, value);
                            matched_fixed = true;
                        }
                    }
                    // Also store in extended maps (for gauge_num_center_path lookups)
                    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
                        extended_sensor_values[String(path)] = value;
                        xSemaphoreGive(sensor_mutex);
                    }
                }

                // Capture meta (units/descriptions) if present
                if (update.containsKey("meta")) {
                    JsonArray metas = update["meta"].as<JsonArray>();
                    for (JsonVariant m : metas) {
                        const char* mpath = m["path"] | "";
                        if (strlen(mpath) == 0) continue;
                        if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
                            if (m.containsKey("units")) {
                                extended_sensor_units[String(mpath)] = String(m["units"].as<const char*>());
                            }
                            // displayName when set, otherwise the path's description
                            const char* mname = m["displayName"] | "";
                            if (!mname[0]) mname = m["description"] | "";
                            if (mname[0]) {
                                extended_sensor_descriptions[String(mpath)] = String(mname);
                            }
                            xSemaphoreGive(sensor_mutex);
                        }
                    }
                }
            }
        }
    }
    // handle pong or ping responses if available
    if (type == WStype_PONG) {
        last_message_time = millis();
        Serial.println("Signal K: received PONG");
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

// ── Metadata (names and units) by REST, as the 4.2" RLCD does ──────────────
// Names normally arrive with each path's first reading (sendMeta=all), but
// only once per connection. When screens are saved (Apply) they're fetched
// again for every configured path, so new paths and renamed Display Names
// show without a restart.
static volatile bool meta_refresh_pending = false;
static volatile unsigned long meta_refresh_at = 0;

static void fetch_metadata_for_path(const String& path) {
    if (path.length() == 0) return;
    String rest_path = path;
    rest_path.replace(".", "/");
    String url = "http://" + server_ip_str + ":" + String(server_port_num) +
                 "/signalk/v1/api/vessels/self/" + rest_path + "/meta";
    HTTPClient http;
    http.setTimeout(1500);
    http.begin(url);
    int code = http.GET();
    if (code == HTTP_CODE_OK) {
        String payload = http.getString();
        DynamicJsonDocument doc(2048);
        if (!deserializeJson(doc, payload)) {
            JsonObject meta = doc.as<JsonObject>();
            if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
                if (meta.containsKey("units"))
                    extended_sensor_units[path] = String(meta["units"].as<const char*>());
                // displayName when set, otherwise the path's description
                const char* mname = meta["displayName"] | "";
                if (!mname[0]) mname = meta["description"] | "";
                if (mname[0]) extended_sensor_descriptions[path] = String(mname);
                xSemaphoreGive(sensor_mutex);
            }
        }
    } else {
        Serial.printf("[SK] Metadata fetch failed for %s: %d\n", path.c_str(), code);
    }
    http.end();
}

// Every configured path whose name or units are shown: gauge paths and the
// centre / Single Value paths (the Wind screen's labels are fixed)
static void fetch_all_metadata() {
    std::vector<String> paths;
    auto add = [&](const String& p) {
        if (p.length() == 0) return;
        for (const String& q : paths) if (q == p) return;
        paths.push_back(p);
    };
    for (int i = 0; i < TOTAL_PARAMS; i++) add(signalk_paths[i]);
    for (int s = 0; s < NUM_SCREENS; s++) add(String(screen_configs[s].gauge_num_center_path));
    for (const String& p : paths) {
        if (!signalk_enabled || !ws_client.isConnected()) break;
        fetch_metadata_for_path(p);
        ws_client.loop();               // keep the live data flowing meanwhile
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    Serial.printf("[SK] Fetched metadata for %d paths\n", (int)paths.size());
}

// FreeRTOS task for Signal K updates (runs on core 0)
// Task to run the WebSocket loop
static void signalk_task(void *parameter) {
    Serial.println("Signal K WebSocket task started");
    vTaskDelay(pdMS_TO_TICKS(500));

    while (signalk_enabled) {
        // Reconnecting is left to ws_client.loop() (setReconnectInterval).
        // Never call ws_client.begin() again here: begin() drops the library's
        // socket pointer without closing it, so calling it while a connection
        // is still being set up leaks that socket and its internal RAM, and
        // restarts the handshake before it can finish.
        ws_client.loop();

        unsigned long now = millis();

        // Screens were saved: fetch names and units for their paths (here,
        // not in the web page handler, so the page doesn't wait on them)
        if (meta_refresh_pending && ws_client.isConnected() && (long)(now - meta_refresh_at) >= 0) {
            meta_refresh_pending = false;
            fetch_all_metadata();
            now = millis();
        }

        // send periodic ping if connected
        if (ws_client.isConnected()) {
            if (now - last_message_time >= PING_INTERVAL_MS) {
                ws_client.sendPing();
                Serial.println("Signal K: sent PING");
            }
        }

        // detect silent drop: no messages/pongs for MESSAGE_TIMEOUT_MS
        if (ws_client.isConnected()) {
            if (now - last_message_time >= MESSAGE_TIMEOUT_MS) {
                Serial.println("Signal K: connection idle timeout, forcing disconnect");
                ws_client.disconnect();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    Serial.println("Signal K WebSocket task ended");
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
    
    // Get all 10 paths from configuration (these are set in sensESP_setup)
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        signalk_paths[i] = get_signalk_path_by_index(i);
        Serial.printf("=== ACTIVE Signal K path[%d] = '%s' ===\n", i, signalk_paths[i].c_str());
    }
    
    Serial.println("=== Signal K paths loaded from configuration ===");
    
    // Initialize mutex first
    init_sensor_mutex();
    // create ws queue mutex
    if (ws_queue_mutex == NULL) {
        ws_queue_mutex = xSemaphoreCreateMutex();
    }
    
    // WiFi should already be connected from setup_network()
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("Signal K: WiFi not connected, aborting");
        signalk_enabled = false;
        return;
    }
    Serial.println("Signal K: Starting WebSocket client...");

    // Initialize websocket client
    // subscribe=none prevents server from firehosing all data on connect;
    // sendMeta=all sends each path's meta (displayName, units) with its first value
    ws_client.begin(server_ip_str.c_str(), server_port_num, "/signalk/v1/stream?subscribe=none&sendMeta=all");
    ws_client.onEvent(wsEvent);
    ws_client.setReconnectInterval(RECONNECT_BASE_MS);   // begin() is called once only

    // Create task to pump ws loop
    xTaskCreatePinnedToCore(
        signalk_task,
        "SignalKWS",
        8192,
        NULL,
        3,
        &signalk_task_handle,
        0
    );

    Serial.println("Signal K WebSocket task created successfully");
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
    Serial.println("Signal K disabled (WebSocket disconnected)");
}

// Subscribe to only the active screen's SignalK paths.
// Sends an unsubscribe-all first, then subscribes to only the needed paths.
void subscribe_to_active_screen(int screen_1based) {
    if (screen_1based < 1) screen_1based = 1;
    int idx = screen_1based - 1;
    int base = idx * PARAMS_PER_SCREEN;

    // Unsubscribe from everything first
    String unsub = "{\"context\":\"*\",\"unsubscribe\":[{\"path\":\"*\"}]}";

    // Build subscribe for only this screen's paths
    String out = screen_subscribe_msg(idx);

    if (ws_client.isConnected()) {
        ws_client.sendTXT(unsub);
        ws_client.sendTXT(out);
        Serial.printf("[SK] Subscribed to %d paths for screen %d\n",
                      PARAMS_PER_SCREEN, screen_1based);
    } else {
        enqueue_outgoing(unsub);
        enqueue_outgoing(out);
        Serial.printf("[SK] Queued subscription for screen %d (WS not connected)\n", screen_1based);
    }
}

// Rebuild the subscription list from current configuration and (re)send it
// over the active WebSocket connection if connected. If the WS is not
// connected, the updated paths will be used when connection is (re)established.
void refresh_signalk_subscriptions() {
    // Reload signalk_paths from configuration
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        signalk_paths[i] = get_signalk_path_by_index(i);
        Serial.printf("[SignalK] refreshed path[%d] = '%s'\n", i, signalk_paths[i].c_str());
    }

    // Re-subscribe to only the active screen
    subscribe_to_active_screen(ui_get_current_screen());

    // Fetch names and units again a moment later (several saves fetch once)
    meta_refresh_at = millis() + 2000;
    meta_refresh_pending = true;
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

// True if this path sends text. text is "" once it's older than the
// No data after time, so the screen can show "--".
bool get_live_text_by_path(const String& path, String& text) {
    text = "";
    if (path.length() == 0) return false;
    bool found = false;
    if (sensor_mutex != NULL && xSemaphoreTake(sensor_mutex, pdMS_TO_TICKS(50))) {
        auto it = extended_sensor_text.find(path);
        if (it != extended_sensor_text.end()) { text = it->second; found = true; }
        xSemaphoreGive(sensor_mutex);
    }
    if (found && no_data(get_sensor_age_ms_by_path(path))) text = "";
    return found;
}

float get_live_value_by_path(const String& path) {
    if (path.length() == 0) return NAN;
    for (int i = 0; i < TOTAL_PARAMS; i++) {
        if (signalk_paths[i] == path) return get_live_sensor_value(i);
    }
    if (no_data(get_sensor_age_ms_by_path(path))) return NAN;
    return get_sensor_value_by_path(path);
}
