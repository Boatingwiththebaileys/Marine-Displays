// imu_i2c.cpp — I2C motion sensor (IMU) as a data source (see the header)

#include "imu_i2c.h"
#include "nmea2000_config.h"     // data_route_value, DataAngleKind
#include "imu_calibration.h"     // heading / pitch / roll / rate of turn, and calibration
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
    // Worked out from the readings (imu_calibration.cpp)
    F_IMU_HEADING, F_IMU_PITCH, F_IMU_ROLL, F_IMU_ROT,
    // G meter, as in an aircraft: the load factor along the boat's up axis
    F_IMU_G, F_IMU_G_MAX, F_IMU_G_MIN,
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
    {F_IMU_HEADING, "Magnetic Heading", "",    0, "HDG"},     // degrees, as N2K heading
    {F_IMU_PITCH, "Pitch",            "rad",   1, "PITCH"},
    {F_IMU_ROLL,  "Roll",             "rad",   1, "ROLL"},
    {F_IMU_ROT,   "Rate of Turn",     "rad",   1, "ROT"},     // rad/s, as N2K rate of turn
    {F_IMU_G,     "G Load",           "G",     2, "G"},       // 1.00 at rest, level
    {F_IMU_G_MAX, "G Load Max",       "G",     2, "G MAX"},   // since start-up or reset
    {F_IMU_G_MIN, "G Load Min",       "G",     2, "G MIN"},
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

int imu_angle_kind(int id) {
    switch (id) {
        case F_IMU_HEADING: return DATA_ANGLE_BEARING;
        case F_IMU_PITCH: case F_IMU_ROLL: return DATA_ANGLE_PLAIN;
        case F_IMU_ROT: return DATA_ANGLE_RATE;
    }
    return DATA_ANGLE_NONE;
}

// ── State ────────────────────────────────────────────────────────────────
static const char* PREFS_NS = "imu";
static const uint32_t READ_MS = 20;          // read 50 times a second (for the Madgwick filter)...
static const uint32_t PUBLISH_MS = 100;      // ...and hand the values to the displays 10 times a second
static uint32_t g_last_publish_ms = 0;
static const uint32_t RETRY_MS = 5000;       // looking for a sensor that isn't answering
static const uint8_t ICM_ADDRS[2] = {0x69, 0x68};   // Adafruit board: 0x69, or 0x68 with AD0 bridged

static uint8_t g_source = IMU_SRC_NONE;
static uint8_t g_fwd_axis = 0, g_up_axis = 4;     // mounting: +X to the bow, +Z up

// ── Mounting orientation ─────────────────────────────────────────────────
static const char* const AXIS_NAMES[6] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};
static void axis_vec(uint8_t a, float v[3]) {
    v[0] = v[1] = v[2] = 0;
    v[a / 2] = (a % 2) ? -1.0f : 1.0f;
}
static bool axes_ok(uint8_t fwd, uint8_t up) { return fwd < 6 && up < 6 && fwd / 2 != up / 2; }

// Sensor axes -> boat axes (X forward, Y port, Z up)
static void to_boat(float x, float y, float z, float out[3]) {
    float F[3], U[3], P[3];
    axis_vec(g_fwd_axis, F);
    axis_vec(g_up_axis, U);
    P[0] = U[1] * F[2] - U[2] * F[1];                 // port = up x forward
    P[1] = U[2] * F[0] - U[0] * F[2];
    P[2] = U[0] * F[1] - U[1] * F[0];
    out[0] = x * F[0] + y * F[1] + z * F[2];
    out[1] = x * P[0] + y * P[1] + z * P[2];
    out[2] = x * U[0] + y * U[1] + z * U[2];
}

bool imu_set_orientation(uint8_t fwd, uint8_t up) {
    if (!axes_ok(fwd, up)) return false;
    if (fwd == g_fwd_axis && up == g_up_axis) return true;
    g_fwd_axis = fwd;
    g_up_axis = up;
    Preferences p;
    if (p.begin(PREFS_NS, false)) {
        p.putUChar("fwd", fwd);
        p.putUChar("up", up);
        p.end();
    }
    imu_cal_clear_all();                              // made for the old mounting
    Serial.printf("[IMU] Mounting: %s to the bow, %s up\n", AXIS_NAMES[fwd], AXIS_NAMES[up]);
    return true;
}
static Adafruit_ICM20948 g_icm;
static uint8_t  g_addr = 0;                  // address it answered on; 0 = not connected
static uint32_t g_next_try_ms = 0;
static uint32_t g_last_read_ms = 0;
static uint8_t  g_fails = 0;                 // reads in a row it didn't answer
static uint32_t g_reads = 0;
static String   g_scan;                      // other I2C devices seen, for the status line
static float    g_last[FIELD_COUNT];         // last values, for the Data Setup page
static bool     g_have_last = false;

// ── G meter ──────────────────────────────────────────────────────────────
// As an aircraft's: the normal load factor, n = (specific force along the
// boat's up axis) / g. The accelerometer measures specific force (it reads
// +1 g up at rest), so n is 1.00 sitting level, above 1 when the hull is
// pushed up (climbing a wave, landing off one, a slam), below 1 falling off
// a crest, 0 in free fall. Along the boat's own axis, as the pilot feels it,
// so heeled 20 degrees at rest it reads cos 20 = 0.94. Damped a little like a
// meter's needle; the max and min hold the peaks until reset.
static const float G_STD = 9.80665f;
static const float G_TAU_S = 0.1f;           // damping of the reading
static float g_load = NAN, g_load_max = NAN, g_load_min = NAN;

static void g_update(float acc_up, float dt) {
    float n = acc_up / G_STD;
    if (!isfinite(n)) return;
    if (isnan(g_load) || dt <= 0.0f || dt > 0.5f) g_load = n;
    else g_load += (1.0f - expf(-dt / G_TAU_S)) * (n - g_load);
    if (isnan(g_load_max) || g_load > g_load_max) g_load_max = g_load;
    if (isnan(g_load_min) || g_load < g_load_min) g_load_min = g_load;
}

void imu_g_reset() {
    g_load_max = g_load_min = g_load;
    Serial.println("[IMU] G max / min reset");
}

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

// v[0..9]: the readings. Every reading goes to the filter; 10 times a second
// the readings and the filter's result (v[10..13]) go to the displays (and a
// calibration in progress)
static void publish(float v[FIELD_COUNT]) {
    static uint32_t last_ms = 0;
    uint32_t now = millis();
    const float dt = last_ms ? (now - last_ms) / 1000.0f : 0.0f;
    imu_ahrs_update(&v[1], &v[4], &v[7], dt);
    g_update(v[3], dt);                       // every reading, so the peaks are caught
    last_ms = now;
    if (now - g_last_publish_ms < PUBLISH_MS) return;
    g_last_publish_ms = now;
    imu_cal_feed(&v[1], &v[4], &v[7]);
    ImuAttitude at = imu_ahrs_get();
    v[10] = at.heading_deg;
    v[11] = at.pitch_rad;
    v[12] = at.roll_rad;
    v[13] = at.rot_rad_s;
    v[14] = g_load;
    v[15] = g_load_max;
    v[16] = g_load_min;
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
    g_load = g_load_max = g_load_min = NAN;   // start again with the next reading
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
            // The chip's own low-pass filters, below half the 50 / s reading
            // rate: takes out engine and hull vibration before the filter
            g_icm.enableAccelDLPF(true, ICM20X_ACCEL_FREQ_11_5_HZ);
            g_icm.enableGyrolDLPF(true, ICM20X_GYRO_FREQ_11_6_HZ);
            imu_ahrs_reset();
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
    // During a calibration: still for step 1, slow circles (3°/s) for step 2
    static float swing_hdg = 0;
    static uint32_t last_ms = 0;
    uint32_t now_ms = millis();
    float dt = last_ms ? (now_ms - last_ms) / 1000.0f : 0.1f;
    last_ms = now_ms;
    const ImuCalState cs = imu_cal_state();
    const float TWO_PI_F = 6.2831853f, G = 9.80665f;
    auto noise = [](float a) { return a * ((float)(esp_random() % 2001) / 1000.0f - 1.0f); };
    // Roll (starboard down +), pitch (bow up +), heading, radians; and their rates
    float sea = cs == IMU_CAL_LEVEL ? 0.05f : cs == IMU_CAL_SWING ? 0.3f : 1.0f;   // calmer while calibrating
    float roll  = sea * (0.10f * sinf(TWO_PI_F * t / 6.5f) + 0.03f * sinf(TWO_PI_F * t / 11.0f + 1.0f));
    float pitch = 0.02f + sea * 0.04f * sinf(TWO_PI_F * t / 4.3f);
    float hdg   = 0.8f + 0.35f * sinf(TWO_PI_F * t / 90.0f);
    if (cs == IMU_CAL_SWING) { swing_hdg += 0.0524f * dt; hdg = swing_hdg; }      // 3°/s
    else swing_hdg = hdg;
    float droll  = 0.10f * TWO_PI_F / 6.5f * cosf(TWO_PI_F * t / 6.5f)
                 + 0.03f * TWO_PI_F / 11.0f * cosf(TWO_PI_F * t / 11.0f + 1.0f);
    float dpitch = 0.04f * TWO_PI_F / 4.3f * cosf(TWO_PI_F * t / 4.3f);
    float dhdg   = cs == IMU_CAL_SWING ? 0.0524f : 0.35f * TWO_PI_F / 90.0f * cosf(TWO_PI_F * t / 90.0f);
    droll *= sea; dpitch *= sea;
    float sr = sinf(roll), cr = cosf(roll), sp = sinf(pitch), cp = cosf(pitch);

    v[0] = 273.15f + 31.0f + 0.5f * sinf(t / 60.0f) + noise(0.05f);        // temperature, K
    // Accelerometer at rest reads +1 g up: x forward, y to port, z up
    v[1] = -G * sp + noise(0.05f);
    v[2] =  G * sr * cp + noise(0.05f);
    // ...plus heave: the hull rising and falling ~0.3 m on the waves, so the
    // G load moves about 1.00
    v[3] =  G * cr * cp - sea * 0.3f * powf(TWO_PI_F / 4.3f, 2) * sinf(TWO_PI_F * t / 4.3f + 0.5f) + noise(0.05f);
    v[4] = droll + noise(0.005f);                                           // gyro, rad/s
    v[5] = dpitch + noise(0.005f);
    v[6] = dhdg + noise(0.003f);
    // Earth's field: 20 uT horizontal (towards magnetic north), 45 uT down
    const float H = 20.0f, Z = -45.0f;
    float fx = H * cosf(hdg), fy = H * sinf(hdg);   // in the level boat's axes
    // Up, as the tilted sensor sees it, is (-sp, sr cp, cr cp) (as the
    // accelerometer above); the vertical field (Z, up +) goes along it
    float mx = fx * cp - Z * sp, my = fy * cr + Z * sr * cp, mz = Z * cr * cp;
    // Iron near the sensor, so there's something to calibrate: an offset
    // (hard iron) and a stretch (soft iron)
    v[7] = 1.12f * mx + 0.08f * my + 6.0f + noise(0.3f);
    v[8] = 0.08f * mx + 0.90f * my - 4.0f + noise(0.3f);
    v[9] = mz + 3.0f + noise(0.3f);
}

// ── Running ──────────────────────────────────────────────────────────────
uint8_t imu_source() { return g_source; }
bool imu_active() {
    return g_source == IMU_SRC_DEMO || (g_source == IMU_SRC_ICM20948 && g_addr != 0);
}

void imu_begin() {
    Preferences p;
    if (p.begin(PREFS_NS, true)) {
        g_source = p.getUChar("src", IMU_SRC_NONE);
        g_fwd_axis = p.getUChar("fwd", 0);
        g_up_axis = p.getUChar("up", 4);
        p.end();
    }
    if (!axes_ok(g_fwd_axis, g_up_axis)) { g_fwd_axis = 0; g_up_axis = 4; }
    imu_cal_begin();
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
    imu_ahrs_reset();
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
    // Still there? (A cable can come loose; getEvent can't tell.) Every 10th reading.
    // Three missed checks in a row: gone.
    static uint8_t check = 0;
    if (++check >= 10) {
        check = 0;
        if (!device_answers(g_addr)) {
            if (++g_fails >= 3) {
                Serial.printf("[IMU] ICM20948 at 0x%02X stopped answering\n", g_addr);
                disconnect();
                g_next_try_ms = now + RETRY_MS;
            }
            return;
        }
        g_fails = 0;
    }
    sensors_event_t acc, gyr, tmp, mag;
    if (!g_icm.getEvent(&acc, &gyr, &tmp, &mag)) return;
    v[0] = tmp.temperature + 273.15f;
    // In boat axes (X forward, Y port, Z up), from the mounting setting.
    // The ICM-20948's magnetometer (an AK09916 inside it) has its Y and Z
    // axes the other way round to the accelerometer's; the library passes
    // them on as they are, so they're turned first.
    to_boat(acc.acceleration.x, acc.acceleration.y, acc.acceleration.z, &v[1]);
    to_boat(gyr.gyro.x, gyr.gyro.y, gyr.gyro.z, &v[4]);
    to_boat(mag.magnetic.x, -mag.magnetic.y, -mag.magnetic.z, &v[7]);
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
    // Mounting: one setting for all three sensors (they're in the one chip)
    for (int k = 0; k < 2; k++) {
        uint8_t cur = k == 0 ? g_fwd_axis : g_up_axis;
        html += k == 0 ? "<div class='form-row'><label>Axis to the bow:</label><select name='fwd'>"
                       : "<div class='form-row'><label>Axis pointing up:</label><select name='up'>";
        for (int a = 0; a < 6; a++)
            html += "<option value='" + String(a) + "'" + sel(cur == a) + ">" + String(AXIS_NAMES[a]) + "</option>";
        html += "</select></div>";
    }
    html += "<p style='color:#888;font-size:0.85em;margin:4px 0 0'>How the sensor board is mounted, using the X / Y / Z arrows printed on it "
            "(flat with X to the bow: +X and +Z). The accelerometer, gyro and magnetometer are in the one chip, so this covers all three. "
            "Readings are then in boat axes: X forward, Y to port, Z up. Changing it clears the IMU calibration.</p>";
    html += "<p style='color:#888;font-size:0.85em;margin:4px 0 0'>Adafruit ICM-20948 9-axis motion sensor on the I2C connector "
            "(3.3 V, GND, SDA = GPIO8, SCL = GPIO9; shared with the touch screen). "
            "Its readings can be chosen in any field on the screen settings, under &ldquo;I2C&rdquo;.</p>";
    html += "<div style='text-align:center;margin-top:10px;'><a class='tab-btn' href='/imu-cal' style='padding:10px 18px;text-decoration:none;display:inline-block'>"
            "IMU Calibration</a></div>";
    html += "<div style='text-align:center;margin-top:12px;'><button class='tab-btn' id='btni2c' type='submit' style='padding:10px 18px;'>Save &amp; Connect</button></div>";
    html += "</form>";
    html += "<table id='vali2c' style='margin:10px auto;font-family:monospace;font-size:0.95em;display:none'>"
            "<tr><th></th><th style='padding:0 10px'>X</th><th style='padding:0 10px'>Y</th><th style='padding:0 10px'>Z</th></tr>"
            "<tr><td>Acceleration (m/s&sup2;)</td><td id='i2c1'></td><td id='i2c2'></td><td id='i2c3'></td></tr>"
            "<tr><td>Gyro (&deg;/s)</td><td id='i2c4'></td><td id='i2c5'></td><td id='i2c6'></td></tr>"
            "<tr><td>Magnetic field (&micro;T)</td><td id='i2c7'></td><td id='i2c8'></td><td id='i2c9'></td></tr>"
            "<tr><td>Temperature (&deg;C)</td><td id='i2c0'></td><td></td><td></td></tr>"
            // Worked out from the readings: with the mounting setting, the saved
            // level and compass calibration, and the heading offset
            "<tr><td colspan='4' style='padding-top:10px;font-family:sans-serif;color:#555'><b>Result</b> "
              "<small id='i2ccal'></small></td></tr>"
            "<tr><td>Magnetic heading</td><td id='i2c10' colspan='3'></td></tr>"
            "<tr><td>Pitch (bow up +)</td><td id='i2c11' colspan='3'></td></tr>"
            "<tr><td>Roll (starboard down +)</td><td id='i2c12' colspan='3'></td></tr>"
            "<tr><td>Rate of turn (starboard +)</td><td id='i2c13' colspan='3'></td></tr>"
            "<tr><td>G load (now / max / min)</td><td id='i2c14'></td><td id='i2c15'></td><td id='i2c16'></td></tr></table>"
            "<div style='text-align:center;margin-top:4px;'><button type='button' class='tab-btn' style='padding:6px 14px;' "
              "onclick=\"fetch('/i2c/greset',{method:'POST'})\">Reset G Max / Min</button></div>";
    html += "<script>"
            "function pollI2c(){"
              "fetch('/i2c/status').then(function(r){return r.json();}).then(function(d){"
                "var el=document.getElementById('sti2c');el.textContent=d.st;"
                "var good=d.v&&d.v.length;"
                "el.style.color=good?'#4a4':d.st==='Off'?'#888':'#c80';el.style.fontWeight=good?'bold':'normal';"
                "document.getElementById('vali2c').style.display=good?'':'none';"
                "if(good){for(var i=0;i<10;i++){var c=document.getElementById('i2c'+i);if(c)c.textContent=d.v[i];}"
                  "var h=parseFloat(d.v[10]),p=parseFloat(d.v[11]),r=parseFloat(d.v[12]),t=parseFloat(d.v[13]);"
                  "var f=function(x,s){return isNaN(x)?'--':x.toFixed(1)+s;};"
                  "document.getElementById('i2c10').textContent=isNaN(h)?'--':('00'+h.toFixed(1)).slice(-5)+'\u00b0';"
                  "document.getElementById('i2c11').textContent=f(p,'\u00b0');"
                  "document.getElementById('i2c12').textContent=f(r,'\u00b0');"
                  "document.getElementById('i2c13').textContent=f(t*60,'\u00b0/min');"
                  "for(var g=14;g<=16;g++){var x=parseFloat(d.v[g]);document.getElementById('i2c'+g).textContent=isNaN(x)?'--':x.toFixed(2)+' G';}"
                  "document.getElementById('i2ccal').textContent='(level '+(d.cal.level?'calibrated':'not calibrated')"
                    "+', compass '+(d.cal.mag?'calibrated':'not calibrated')+')';}"
              "}).catch(function(){});"
              "setTimeout(pollI2c,1000);"
            "}"
            "pollI2c();"
            "function saveI2c(){"
              "var b=document.getElementById('btni2c');b.disabled=true;b.textContent='Connecting...';"
              "fetch('/save-i2c',{method:'POST',body:new URLSearchParams(new FormData(document.getElementById('fi2c')))})"
                ".then(function(r){return r.json();}).then(function(d){b.textContent=d.ok?'Saved':'Not saved';if(d.msg)alert(d.msg);})"
                ".catch(function(){b.textContent='Not saved';})"
                ".finally(function(){setTimeout(function(){b.disabled=false;b.textContent='Save & Connect';},1500);});"
              "return false;"
            "}"
            "</script>";
}

void imu_register_routes(WebServer& server) {
    imu_cal_register_routes(server);          // /imu-cal
    server.on("/save-i2c", HTTP_POST, [&server]() {
        if (server.hasArg("fwd") && server.hasArg("up")) {
            uint8_t fwd = (uint8_t)server.arg("fwd").toInt(), up = (uint8_t)server.arg("up").toInt();
            bool changed = fwd != g_fwd_axis || up != g_up_axis;
            if (!imu_set_orientation(fwd, up)) {
                server.send(200, "application/json",
                            "{\"ok\":false,\"msg\":\"The axis to the bow and the axis pointing up must be at right angles (e.g. +X and +Z).\"}");
                return;
            }
            imu_apply((uint8_t)server.arg("src").toInt());
            server.send(200, "application/json", changed
                ? "{\"ok\":true,\"msg\":\"Mounting changed: the IMU calibration was cleared, so calibrate level and compass again.\"}"
                : "{\"ok\":true}");
            return;
        }
        imu_apply((uint8_t)server.arg("src").toInt());
        server.send(200, "application/json", "{\"ok\":true}");
    });
    server.on("/i2c/greset", HTTP_POST, [&server]() {
        imu_g_reset();
        server.send(200, "application/json", "{\"ok\":true}");
    });
    server.on("/i2c/status", HTTP_GET, [&server]() {
        String j = "{\"st\":\"" + status_text() + "\",\"cal\":{\"level\":" + String(imu_cal_level_saved() ? 1 : 0) +
                   ",\"mag\":" + String(imu_cal_is_saved() ? 1 : 0) + "},\"v\":";
        if (g_have_last) {
            // As shown on the page: °C, m/s², °/s, µT
            j += '[';
            for (int i = 0; i < FIELD_COUNT; i++) {
                float x = g_last[i];
                if (i == 0) x -= 273.15f;
                else if ((i >= 4 && i <= 6) || (i >= 11 && i <= 13)) x *= 57.2957795f;   // rad, rad/s -> °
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
