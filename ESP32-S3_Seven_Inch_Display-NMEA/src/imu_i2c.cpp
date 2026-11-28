// imu_i2c.cpp — I2C motion sensor (IMU) as a data source (see the header)

#include "imu_i2c.h"
#include "nmea2000_config.h"     // data_route_value
#include <Wire.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Adafruit_ICM20X.h>
#include <Adafruit_ICM20948.h>
#include <math.h>

// ── Data fields (IDs are saved in settings: never renumber) ─────────────
enum : uint16_t {
    F_IMU_TEMP = 1200,
    F_IMU_ACC_X, F_IMU_ACC_Y, F_IMU_ACC_Z,
    F_IMU_GYR_X, F_IMU_GYR_Y, F_IMU_GYR_Z,
    F_IMU_MAG_X, F_IMU_MAG_Y, F_IMU_MAG_Z,
};

// Raw readings, in the sensor's own axes. Gyro in rad/s (shown as °/s),
// magnetic field in microtesla ("uT": the fonts have no µ).
static const ImuFieldInfo FIELDS[] = {
    {F_IMU_TEMP,  "IMU Temperature",  "K",     1, "IMU T"},
    {F_IMU_ACC_X, "Acceleration X",   "m/s2",  2, "ACC X"},
    {F_IMU_ACC_Y, "Acceleration Y",   "m/s2",  2, "ACC Y"},
    {F_IMU_ACC_Z, "Acceleration Z",   "m/s2",  2, "ACC Z"},
    {F_IMU_GYR_X, "Gyro X",           "rad/s", 1, "GYR X"},
    {F_IMU_GYR_Y, "Gyro Y",           "rad/s", 1, "GYR Y"},
    {F_IMU_GYR_Z, "Gyro Z",           "rad/s", 1, "GYR Z"},
    {F_IMU_MAG_X, "Magnetic Field X", "uT",    1, "MAG X"},
    {F_IMU_MAG_Y, "Magnetic Field Y", "uT",    1, "MAG Y"},
    {F_IMU_MAG_Z, "Magnetic Field Z", "uT",    1, "MAG Z"},
};
static const int FIELD_COUNT = sizeof(FIELDS) / sizeof(FIELDS[0]);

int imu_field_count() { return FIELD_COUNT; }
const ImuFieldInfo* imu_field_at(int i) { return (i >= 0 && i < FIELD_COUNT) ? &FIELDS[i] : nullptr; }
const ImuFieldInfo* imu_field_info(int id) {
    if (id < IMU_FIELD_FIRST || id > IMU_FIELD_LAST) return nullptr;
    for (int i = 0; i < FIELD_COUNT; i++) if (FIELDS[i].id == id) return &FIELDS[i];
    return nullptr;
}
bool imu_decimals_for_label(const char* label, uint8_t* decimals) {
    if (!label || !label[0]) return false;
    for (int i = 0; i < FIELD_COUNT; i++)
        if (strcmp(label, FIELDS[i].label) == 0) { *decimals = FIELDS[i].decimals; return true; }
    return false;
}
const char* imu_abbrev_for_label(const char* label) {
    if (!label || !label[0]) return nullptr;
    for (int i = 0; i < FIELD_COUNT; i++)
        if (strcmp(label, FIELDS[i].label) == 0) return FIELDS[i].abbrev;
    return nullptr;
}
const char* imu_sensor_name() { return "ICM20948"; }

// ── State ────────────────────────────────────────────────────────────────
static const char* PREFS_NS = "imu";
static const uint32_t READ_MS = 100;         // 10 readings a second
static const uint32_t RETRY_MS = 5000;       // looking for a sensor that isn't answering
static const uint8_t ICM_ADDRS[2] = {0x69, 0x68};   // Adafruit board: 0x69, or 0x68 with AD0 bridged

static uint8_t g_source = IMU_SRC_NONE;
static Adafruit_ICM20948 g_icm;
static uint8_t  g_addr = 0;                  // address it answered on; 0 = not connected
static uint32_t g_next_try_ms = 0;
static uint32_t g_last_read_ms = 0;
static uint8_t  g_fails = 0;                 // reads in a row it didn't answer
static uint32_t g_reads = 0;
static String   g_scan;                      // other I2C devices seen, for the status line
static float    g_last[FIELD_COUNT];         // last values, for the Data Setup page
static bool     g_have_last = false;

// Every device answering on the bus, e.g. "0x14 0x24 0x38"
static String i2c_scan() {
    String s;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            char b[6];
            snprintf(b, sizeof(b), "0x%02X", a);
            if (s.length()) s += ' ';
            s += b;
        }
    }
    return s;
}

static bool device_answers(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

static void publish(const float v[FIELD_COUNT]) {
    for (int i = 0; i < FIELD_COUNT; i++) {
        g_last[i] = v[i];
        if (isfinite(v[i])) data_route_value(FIELDS[i].id, v[i]);
    }
    g_have_last = true;
    g_reads++;
}

static void disconnect() {
    g_addr = 0;
    g_fails = 0;
    g_have_last = false;
}

// Look for the sensor; set it up if it answers
static void try_connect() {
    for (uint8_t a : ICM_ADDRS) {
        if (!device_answers(a)) continue;
        // The board's other devices stay on the bus at 400 kHz; begin_I2C
        // leaves the bus as it is (Wire is already started).
        if (g_icm.begin_I2C(a, &Wire)) {
            g_addr = a;
            g_fails = 0;
            Serial.printf("[IMU] ICM20948 found at 0x%02X\n", a);
            return;
        }
        Serial.printf("[IMU] Device at 0x%02X answered but isn't an ICM20948\n", a);
    }
    g_scan = i2c_scan();
    Serial.printf("[IMU] No ICM20948 found. I2C devices answering: %s\n",
                  g_scan.length() ? g_scan.c_str() : "none");
}

// ── Demonstration data ───────────────────────────────────────────────────
// The boat rolling and pitching in a short sea, turning slowly: gravity and
// the earth's magnetic field seen from the tilting sensor, and the turn rates.
static void demo_reading(float v[FIELD_COUNT]) {
    const float t = millis() / 1000.0f;
    const float TWO_PI_F = 6.2831853f, G = 9.80665f;
    auto noise = [](float a) { return a * ((float)(esp_random() % 2001) / 1000.0f - 1.0f); };
    // Roll (starboard down +), pitch (bow up +), heading, radians; and their rates
    float roll  = 0.10f * sinf(TWO_PI_F * t / 6.5f) + 0.03f * sinf(TWO_PI_F * t / 11.0f + 1.0f);
    float pitch = 0.02f + 0.04f * sinf(TWO_PI_F * t / 4.3f);
    float hdg   = 0.8f + 0.35f * sinf(TWO_PI_F * t / 90.0f);
    float droll  = 0.10f * TWO_PI_F / 6.5f * cosf(TWO_PI_F * t / 6.5f)
                 + 0.03f * TWO_PI_F / 11.0f * cosf(TWO_PI_F * t / 11.0f + 1.0f);
    float dpitch = 0.04f * TWO_PI_F / 4.3f * cosf(TWO_PI_F * t / 4.3f);
    float dhdg   = 0.35f * TWO_PI_F / 90.0f * cosf(TWO_PI_F * t / 90.0f);
    float sr = sinf(roll), cr = cosf(roll), sp = sinf(pitch), cp = cosf(pitch);

    v[0] = 273.15f + 31.0f + 0.5f * sinf(t / 60.0f) + noise(0.05f);        // temperature, K
    // Accelerometer at rest reads +1 g up: x forward, y to port, z up
    v[1] = -G * sp + noise(0.05f);
    v[2] =  G * sr * cp + noise(0.05f);
    v[3] =  G * cr * cp + noise(0.05f);
    v[4] = droll + noise(0.005f);                                           // gyro, rad/s
    v[5] = dpitch + noise(0.005f);
    v[6] = dhdg + noise(0.003f);
    // Earth's field: 20 uT horizontal (towards magnetic north), 45 uT down
    const float H = 20.0f, Z = -45.0f;
    float fx = H * cosf(hdg), fy = H * sinf(hdg);   // in the level boat's axes
    v[7] = fx * cp + Z * sp + noise(0.3f);
    v[8] = fy * cr - Z * sr * cp + noise(0.3f);
    v[9] = Z * cr * cp + noise(0.3f);
}

// ── Running ──────────────────────────────────────────────────────────────
uint8_t imu_source() { return g_source; }

void imu_begin() {
    Preferences p;
    if (p.begin(PREFS_NS, true)) {
        g_source = p.getUChar("src", IMU_SRC_NONE);
        p.end();
    }
    if (g_source > IMU_SRC_DEMO) g_source = IMU_SRC_NONE;
    disconnect();
    g_next_try_ms = 0;
    Serial.printf("[IMU] Source: %s\n", g_source == IMU_SRC_ICM20948 ? "ICM20948"
                                       : g_source == IMU_SRC_DEMO ? "demonstration" : "none");
    if (g_source == IMU_SRC_ICM20948) { try_connect(); g_next_try_ms = millis() + RETRY_MS; }
}

void imu_apply(uint8_t source) {
    if (source > IMU_SRC_DEMO) source = IMU_SRC_NONE;
    Preferences p;
    if (p.begin(PREFS_NS, false)) {
        p.putUChar("src", source);
        p.end();
    }
    g_source = source;
    disconnect();
    g_reads = 0;
    g_scan = "";
    g_next_try_ms = 0;                        // look for the sensor on the next loop
}

void imu_loop() {
    if (g_source == IMU_SRC_NONE) return;
    const uint32_t now = millis();
    if (now - g_last_read_ms < READ_MS) return;
    g_last_read_ms = now;
    float v[FIELD_COUNT];

    if (g_source == IMU_SRC_DEMO) {
        demo_reading(v);
        publish(v);
        return;
    }

    // ICM20948
    if (!g_addr) {
        if ((int32_t)(now - g_next_try_ms) < 0) return;
        try_connect();
        g_next_try_ms = now + RETRY_MS;
        if (!g_addr) return;
    }
    // Still there? (A cable can come loose; getEvent can't tell.)
    if (!device_answers(g_addr)) {
        if (++g_fails >= 3) {
            Serial.printf("[IMU] ICM20948 at 0x%02X stopped answering\n", g_addr);
            disconnect();
            g_next_try_ms = now + RETRY_MS;
        }
        return;
    }
    g_fails = 0;
    sensors_event_t acc, gyr, tmp, mag;
    if (!g_icm.getEvent(&acc, &gyr, &tmp, &mag)) return;
    v[0] = tmp.temperature + 273.15f;
    v[1] = acc.acceleration.x;  v[2] = acc.acceleration.y;  v[3] = acc.acceleration.z;
    v[4] = gyr.gyro.x;          v[5] = gyr.gyro.y;          v[6] = gyr.gyro.z;
    v[7] = mag.magnetic.x;      v[8] = mag.magnetic.y;      v[9] = mag.magnetic.z;
    publish(v);
}

// ── Data Setup page ──────────────────────────────────────────────────────
static String status_text() {
    switch (g_source) {
        case IMU_SRC_DEMO:
            return "Demonstration data: " + String(g_reads) + " readings";
        case IMU_SRC_ICM20948:
            if (g_addr) {
                char b[64];
                snprintf(b, sizeof(b), "ICM20948 at 0x%02X: %lu readings", g_addr, (unsigned long)g_reads);
                return String(b);
            }
            return "No ICM20948 found. Devices answering on the I2C bus: " +
                   (g_scan.length() ? g_scan : String("none")) +
                   ". Retrying every 5 s.";
        default:
            return "Off";
    }
}

void imu_settings_html(String& html) {
    auto sel = [](bool on) { return on ? String(" selected") : String(); };
    html += "<h3 style='margin-top:26px;border-top:1px solid #e6e9f2;padding-top:16px;'>I2C</h3>";
    html += "<form id='fi2c' onsubmit='return saveI2c()'>";
    html += "<div class='form-row'><label>Status:</label><span id='sti2c' style='color:#888'>checking...</span></div>";
    html += "<div class='form-row'><label>Sensor:</label><select name='src'>"
            "<option value='0'" + sel(g_source == IMU_SRC_NONE) + ">None</option>"
            "<option value='1'" + sel(g_source == IMU_SRC_ICM20948) + ">ICM20948</option>"
            "<option value='2'" + sel(g_source == IMU_SRC_DEMO) + ">Demonstration (synthetic data)</option></select></div>";
    html += "<p style='color:#888;font-size:0.85em;margin:4px 0 0'>Adafruit ICM-20948 9-axis motion sensor on the I2C connector "
            "(3.3 V, GND, SDA = GPIO8, SCL = GPIO9; shared with the touch screen). "
            "Its readings can be chosen in any field on the screen settings, under &ldquo;I2C&rdquo;.</p>";
    html += "<div style='text-align:center;margin-top:12px;'><button class='tab-btn' id='btni2c' type='submit' style='padding:10px 18px;'>Save &amp; Connect</button></div>";
    html += "</form>";
    html += "<table id='vali2c' style='margin:10px auto;font-family:monospace;font-size:0.95em;display:none'>"
            "<tr><th></th><th style='padding:0 10px'>X</th><th style='padding:0 10px'>Y</th><th style='padding:0 10px'>Z</th></tr>"
            "<tr><td>Acceleration (m/s&sup2;)</td><td id='i2c1'></td><td id='i2c2'></td><td id='i2c3'></td></tr>"
            "<tr><td>Gyro (&deg;/s)</td><td id='i2c4'></td><td id='i2c5'></td><td id='i2c6'></td></tr>"
            "<tr><td>Magnetic field (&micro;T)</td><td id='i2c7'></td><td id='i2c8'></td><td id='i2c9'></td></tr>"
            "<tr><td>Temperature (&deg;C)</td><td id='i2c0'></td><td></td><td></td></tr></table>";
    html += "<script>"
            "function pollI2c(){"
              "fetch('/i2c/status').then(function(r){return r.json();}).then(function(d){"
                "var el=document.getElementById('sti2c');el.textContent=d.st;"
                "var good=d.v&&d.v.length;"
                "el.style.color=good?'#4a4':d.st==='Off'?'#888':'#c80';el.style.fontWeight=good?'bold':'normal';"
                "document.getElementById('vali2c').style.display=good?'':'none';"
                "if(good)for(var i=0;i<10;i++){var c=document.getElementById('i2c'+i);if(c)c.textContent=d.v[i];}"
              "}).catch(function(){});"
              "setTimeout(pollI2c,1000);"
            "}"
            "pollI2c();"
            "function saveI2c(){"
              "var b=document.getElementById('btni2c');b.disabled=true;b.textContent='Connecting...';"
              "fetch('/save-i2c',{method:'POST',body:new URLSearchParams(new FormData(document.getElementById('fi2c')))})"
                ".then(function(r){return r.json();}).then(function(d){b.textContent=d.ok?'Saved':'Not saved';})"
                ".catch(function(){b.textContent='Not saved';})"
                ".finally(function(){setTimeout(function(){b.disabled=false;b.textContent='Save & Connect';},1500);});"
              "return false;"
            "}"
            "</script>";
}

void imu_register_routes(WebServer& server) {
    server.on("/save-i2c", HTTP_POST, [&server]() {
        imu_apply((uint8_t)server.arg("src").toInt());
        server.send(200, "application/json", "{\"ok\":true}");
    });
    server.on("/i2c/status", HTTP_GET, [&server]() {
        String j = "{\"st\":\"" + status_text() + "\",\"v\":";
        if (g_have_last) {
            // As shown on the page: °C, m/s², °/s, µT
            j += '[';
            for (int i = 0; i < FIELD_COUNT; i++) {
                float x = g_last[i];
                if (i == 0) x -= 273.15f;
                else if (i >= 4 && i <= 6) x *= 57.2957795f;
                char b[16];
                snprintf(b, sizeof(b), "%.2f", x);
                if (i) j += ',';
                j += '"'; j += b; j += '"';
            }
            j += ']';
        } else {
            j += "null";
        }
        j += '}';
        server.send(200, "application/json", j);
    });
}
