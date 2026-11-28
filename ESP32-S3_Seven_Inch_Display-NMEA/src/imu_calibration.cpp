// imu_calibration.cpp — IMU calibration for a boat (see the header)

#include "imu_calibration.h"
#include "imu_i2c.h"
#include "psram_alloc.h"
#include "network_setup.h"     // web_page_style
#include <Preferences.h>
#include <WebServer.h>
#include <math.h>

static const float RAD2DEG = 57.2957795f;
static const float G_STD   = 9.80665f;

// ── Saved calibration ────────────────────────────────────────────────────
struct SavedCal {
    uint32_t magic;
    uint8_t  level_ok;      // up / gyro_bias valid
    float    up[3];         // unit vector, sensor axes
    float    gyro_bias[3];  // rad/s
    uint8_t  mag_ok;        // c / W valid
    float    c[2];          // hard iron: centre of the levelled readings, uT
    float    W[2][2];       // soft iron: ellipse -> circle
    float    radius;        // horizontal field strength, uT
    float    err_pct;       // fit quality when saved
    float    hdg_offset;    // degrees added to the heading (sensor not quite fore and aft)
};
static const uint32_t CAL_MAGIC = 0x31434D49;   // "IMC1"
static const char* PREFS_NS = "imucal";
static SavedCal g_saved;     // in use
static SavedCal g_work;      // being worked out (copied to g_saved by Save)

// Boat axes in sensor coordinates, from a level reference
struct Frame { float up[3], fwd[3], stbd[3]; };

static float dot3(const float a[3], const float b[3]) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static void cross3(const float a[3], const float b[3], float o[3]) {
    o[0] = a[1]*b[2] - a[2]*b[1];
    o[1] = a[2]*b[0] - a[0]*b[2];
    o[2] = a[0]*b[1] - a[1]*b[0];
}
static bool norm3(float v[3]) {
    float n = sqrtf(dot3(v, v));
    if (n < 1e-6f) return false;
    v[0] /= n; v[1] /= n; v[2] /= n;
    return true;
}
static float wrap180(float d) { while (d > 180) d -= 360; while (d < -180) d += 360; return d; }
static float wrap360(float d) { d = fmodf(d, 360.0f); return d < 0 ? d + 360.0f : d; }

// Forward: the boat's X axis laid level (Y if X points straight up)
static Frame make_frame(const SavedCal& c) {
    Frame f;
    if (c.level_ok) memcpy(f.up, c.up, sizeof(f.up));
    else { f.up[0] = 0; f.up[1] = 0; f.up[2] = 1; }       // as mounted: Z up
    float ax[3] = {1, 0, 0};
    float d = dot3(ax, f.up);
    for (int i = 0; i < 3; i++) f.fwd[i] = ax[i] - d * f.up[i];
    if (!norm3(f.fwd)) {
        float ay[3] = {0, 1, 0};
        d = dot3(ay, f.up);
        for (int i = 0; i < 3; i++) f.fwd[i] = ay[i] - d * f.up[i];
        norm3(f.fwd);
    }
    cross3(f.fwd, f.up, f.stbd);                          // forward x up = starboard
    return f;
}

// The field levelled with the current tilt: (forward, starboard) components
static bool level_field(const Frame& fr, const float acc[3], const float mag[3], float* qf, float* qs) {
    float U[3] = {acc[0], acc[1], acc[2]};
    if (!norm3(U)) return false;
    float F[3];
    float d = dot3(fr.fwd, U);
    for (int i = 0; i < 3; i++) F[i] = fr.fwd[i] - d * U[i];
    if (!norm3(F)) return false;
    float S[3];
    cross3(F, U, S);
    *qf = dot3(mag, F);
    *qs = dot3(mag, S);
    return true;
}

// Heading from a levelled field: the bow's angle clockwise from magnetic north
static float field_heading(float pf, float ps) {
    return wrap360(atan2f(-ps, pf) * RAD2DEG);
}

static void apply_soft(const SavedCal& c, float qf, float qs, float* pf, float* ps) {
    float x = qf - c.c[0], y = qs - c.c[1];
    *pf = c.W[0][0] * x + c.W[0][1] * y;
    *ps = c.W[1][0] * x + c.W[1][1] * y;
}

// ── Calibration in progress ──────────────────────────────────────────────
static ImuCalState g_state = IMU_CAL_IDLE;
static char g_text[240], g_hint[120], g_title[80];

// Step 1
static const int LEVEL_READINGS = 80;           // 8 s at 10 readings / s
static int   g_lvl_n = 0;
static double g_lvl_acc[3], g_lvl_gyr[3];

// Step 2
static const int MAX_SAMPLES = 1500;
static float (*g_sx) = psram_array<float>(MAX_SAMPLES);
static float (*g_sy) = psram_array<float>(MAX_SAMPLES);
static int   g_ns = 0;
static int   g_keep_every = 1, g_skip = 0;      // halves the readings kept when full
static float g_yaw_deg = 0, g_turn_deg = 0, g_turn_max = 0;
static uint8_t g_hits[36];
static uint32_t g_last_turning_ms = 0;
static uint32_t g_last_feed_ms = 0;
static const float TURNS_NEEDED = 2.0f;
static const int   HITS_NEEDED = 2;

// Step 3
static bool  g_fit_ok = false;
static float g_fit_err = 0, g_dev_before = 0, g_dev_after = 0;

static void persist();

static void set_text(const char* title, const char* text) {
    snprintf(g_title, sizeof(g_title), "%s", title);
    snprintf(g_text, sizeof(g_text), "%s", text);
    g_hint[0] = '\0';
}

static uint32_t g_done_ms = 0;          // when IMU_CAL_DONE was reached

static void enter_level() {
    g_state = IMU_CAL_LEVEL;
    g_lvl_n = 0;
    memset(g_lvl_acc, 0, sizeof(g_lvl_acc));
    memset(g_lvl_gyr, 0, sizeof(g_lvl_gyr));
    set_text("Level and still",
             "Moored or stopped in calm water, with the boat at its normal trim and nobody moving about: "
             "keep it as still as you can until the bar is full (about 8 seconds).");
}

static void enter_swing() {
    g_state = IMU_CAL_SWING;
    g_ns = 0; g_keep_every = 1; g_skip = 0;
    g_yaw_deg = 0; g_turn_deg = 0; g_turn_max = 0;
    memset(g_hits, 0, sizeof(g_hits));
    g_last_turning_ms = millis();
    g_fit_ok = false;
    set_text("Compass, step 1 of 2: Turn two slow circles",
             "In calm, open water away from other boats, buoys and steel: motor slowly in a steady circle, "
             "always the same way round, until the ring is full and 2 turns are counted. "
             "Take at least 2 minutes for each circle.");
}

static void fail(const char* why) {
    g_state = IMU_CAL_FAILED;
    set_text("Calibration didn't work", why);
}

// ── 2D ellipse fit ───────────────────────────────────────────────────────
// Least squares for A x² + B xy + C y² + D x + E y = 1 (readings centred and
// scaled first, for accuracy). Gives the centre c and W such that
// W (q - c) lies on a circle of radius R: W = R * sqrt(ellipse matrix).
static bool solve5(double M[5][6]) {
    for (int col = 0; col < 5; col++) {
        int piv = col;
        for (int r = col + 1; r < 5; r++) if (fabs(M[r][col]) > fabs(M[piv][col])) piv = r;
        if (fabs(M[piv][col]) < 1e-12) return false;
        if (piv != col) for (int k = 0; k < 6; k++) { double t = M[col][k]; M[col][k] = M[piv][k]; M[piv][k] = t; }
        for (int r = 0; r < 5; r++) {
            if (r == col) continue;
            double f = M[r][col] / M[col][col];
            for (int k = col; k < 6; k++) M[r][k] -= f * M[col][k];
        }
    }
    for (int r = 0; r < 5; r++) M[r][5] /= M[r][r];
    return true;
}

static bool fit_ellipse(const float* xs, const float* ys, int n, float c[2], float W[2][2], float* R) {
    if (n < 30) return false;
    double mx = 0, my = 0;
    for (int i = 0; i < n; i++) { mx += xs[i]; my += ys[i]; }
    mx /= n; my /= n;
    double sc = 0;
    for (int i = 0; i < n; i++) sc += (xs[i] - mx) * (xs[i] - mx) + (ys[i] - my) * (ys[i] - my);
    sc = sqrt(sc / n);
    if (sc < 1e-6) return false;
    double M[5][6] = {};
    for (int i = 0; i < n; i++) {
        double x = (xs[i] - mx) / sc, y = (ys[i] - my) / sc;
        double r[5] = {x * x, x * y, y * y, x, y};
        for (int a = 0; a < 5; a++) {
            for (int b = 0; b < 5; b++) M[a][b] += r[a] * r[b];
            M[a][5] += r[a];
        }
    }
    if (!solve5(M)) return false;
    double A = M[0][5], B = M[1][5], C = M[2][5], D = M[3][5], E = M[4][5];
    // Centre: gradient zero -> [2A B; B 2C] x0 = -[D; E]
    double det2 = 4 * A * C - B * B;
    if (det2 <= 1e-12) return false;                       // not an ellipse
    double x0 = (-2 * C * D + B * E) / det2;
    double y0 = (-2 * A * E + B * D) / det2;
    double k = 1 + A * x0 * x0 + B * x0 * y0 + C * y0 * y0;
    if (k <= 0) return false;
    // Ellipse matrix in the original units: (q - c)^T Em (q - c) = 1
    double e11 = A / k / (sc * sc), e12 = B / 2 / k / (sc * sc), e22 = C / k / (sc * sc);
    double det = e11 * e22 - e12 * e12;
    if (e11 <= 0 || det <= 0) return false;
    double radius = 1.0 / sqrt(sqrt(det));                  // geometric mean of the semi-axes
    // sqrt of a 2x2 symmetric positive matrix: (M + sqrt(det) I) / sqrt(trace + 2 sqrt(det))
    double sd = sqrt(det), t = sqrt(e11 + e22 + 2 * sd);
    double s11 = (e11 + sd) / t, s12 = e12 / t, s22 = (e22 + sd) / t;
    c[0] = (float)(mx + sc * x0);
    c[1] = (float)(my + sc * y0);
    W[0][0] = (float)(radius * s11); W[0][1] = (float)(radius * s12);
    W[1][0] = (float)(radius * s12); W[1][1] = (float)(radius * s22);
    *R = (float)radius;
    return true;
}

static void finish_swing() {
    float c[2], W[2][2], R;
    if (!fit_ellipse(g_sx, g_sy, g_ns, c, W, &R)) {
        fail("The readings didn't make an ellipse. Make full, steady circles in open water away from steel, then try again.");
        return;
    }
    if (R < 5.0f || R > 150.0f) {
        char b[200];
        snprintf(b, sizeof(b), "The horizontal field came out at %.0f uT, outside 5-150 uT: the sensor may be too close to "
                 "iron or electrics, or not working. Move it and try again.", R);
        fail(b);
        return;
    }
    g_work.mag_ok = 1;
    memcpy(g_work.c, c, sizeof(c));
    memcpy(g_work.W, W, sizeof(W));
    g_work.radius = R;
    // Quality: spread of the corrected readings around the circle, and the
    // heading error the calibration removes
    double s2 = 0;
    float dev_max = 0, rad_max = 0;
    for (int i = 0; i < g_ns; i++) {
        float pf, ps;
        apply_soft(g_work, g_sx[i], g_sy[i], &pf, &ps);
        float r = sqrtf(pf * pf + ps * ps);
        s2 += (r - R) * (r - R);
        rad_max = fmaxf(rad_max, fabsf(r - R));
        float d = fabsf(wrap180(field_heading(g_sx[i], g_sy[i]) - field_heading(pf, ps)));
        if (d > dev_max) dev_max = d;
    }
    float sd = sqrtf((float)(s2 / g_ns));
    g_fit_err = sd / R * 100.0f;
    g_work.err_pct = g_fit_err;
    g_dev_before = dev_max;
    g_dev_after = atanf(2.0f * sd / R) * RAD2DEG;          // about 2 standard deviations
    g_fit_ok = true;
    g_state = IMU_CAL_REVIEW;
    char b[240];
    snprintf(b, sizeof(b), "Done. Fit %s (%.1f%% spread). Heading error removed: up to %.0f\xC2\xB0; "
             "left: about %.1f\xC2\xB0. Save to start using it, or Retry the circles.",
             g_fit_err < 3 ? "good" : g_fit_err < 6 ? "fair" : "poor", g_fit_err, g_dev_before, g_dev_after);
    set_text("Compass, step 2 of 2: Check and save", b);
}

// ── Feeding readings ─────────────────────────────────────────────────────
static void feed_level(const float acc[3], const float gyr[3]) {
    float an = sqrtf(dot3(acc, acc));
    float wn = sqrtf(dot3(gyr, gyr));
    bool still = fabsf(an - G_STD) < 1.0f && wn < 0.10f;      // gentle rocking is averaged out
    if (!still) {
        if (g_lvl_n > 0) snprintf(g_hint, sizeof(g_hint), "Moving: keep the boat still (starting again)");
        g_lvl_n = 0;
        memset(g_lvl_acc, 0, sizeof(g_lvl_acc));
        memset(g_lvl_gyr, 0, sizeof(g_lvl_gyr));
        return;
    }
    g_hint[0] = '\0';
    for (int i = 0; i < 3; i++) { g_lvl_acc[i] += acc[i]; g_lvl_gyr[i] += gyr[i]; }
    if (++g_lvl_n < LEVEL_READINGS) return;
    float up[3] = {(float)(g_lvl_acc[0] / g_lvl_n), (float)(g_lvl_acc[1] / g_lvl_n), (float)(g_lvl_acc[2] / g_lvl_n)};
    if (!norm3(up)) { fail("No acceleration reading: check the sensor."); return; }
    // Saved straight away: the compass can be done another time
    g_saved.level_ok = 1;
    memcpy(g_saved.up, up, sizeof(up));
    for (int i = 0; i < 3; i++) g_saved.gyro_bias[i] = (float)(g_lvl_gyr[i] / g_lvl_n);
    persist();
    g_state = IMU_CAL_DONE;
    g_done_ms = millis();
    float tilt = acosf(fmaxf(-1.0f, fminf(1.0f, up[2]))) * RAD2DEG;
    char b[200];
    snprintf(b, sizeof(b), "Level saved: the sensor sits %.1f\xC2\xB0 off level, now taken as level. "
             "Pitch, roll and rate of turn use it from now on.", tilt);
    set_text("Level and still: done", b);
    Serial.printf("[IMU CAL] Level saved (sensor %.1f deg off level)\n", tilt);
}

static void feed_swing(const float acc[3], const float gyr[3], const float mag[3], float dt) {
    Frame fr = make_frame(g_work);
    float w[3] = {gyr[0] - g_work.gyro_bias[0], gyr[1] - g_work.gyro_bias[1], gyr[2] - g_work.gyro_bias[2]};
    float rot_dps = -dot3(w, fr.up) * RAD2DEG;                 // to starboard +
    uint32_t now = millis();
    // Turns from the gyro; sectors by where the boat points in the turn
    float d = rot_dps * dt;
    g_yaw_deg = wrap360(g_yaw_deg + d);
    g_turn_deg += d;
    if (fabsf(g_turn_deg) > g_turn_max) g_turn_max = fabsf(g_turn_deg);
    int sec = (int)(g_yaw_deg / 10.0f) % 36;
    if (g_hits[sec] < 255) g_hits[sec]++;
    // Hints
    if (fabsf(rot_dps) > 0.5f) g_last_turning_ms = now;
    if (fabsf(rot_dps) > 6.0f)
        snprintf(g_hint, sizeof(g_hint), "Turning too fast (%.0f\xC2\xB0/s): slow down or make the circle wider", fabsf(rot_dps));
    else if (now - g_last_turning_ms > 15000)
        snprintf(g_hint, sizeof(g_hint), "Not turning: keep going round in a steady circle");
    else if (g_turn_max - fabsf(g_turn_deg) > 45.0f)
        snprintf(g_hint, sizeof(g_hint), "Keep turning the same way round");
    else
        g_hint[0] = '\0';
    // Keep the levelled reading (every other one once the buffer is full, and so on)
    float qf, qs;
    if (level_field(fr, acc, mag, &qf, &qs)) {
        if (++g_skip >= g_keep_every) {
            g_skip = 0;
            if (g_ns >= MAX_SAMPLES) {
                for (int i = 0; i < MAX_SAMPLES / 2; i++) { g_sx[i] = g_sx[2 * i]; g_sy[i] = g_sy[2 * i]; }
                g_ns = MAX_SAMPLES / 2;
                g_keep_every *= 2;
            }
            g_sx[g_ns] = qf; g_sy[g_ns] = qs; g_ns++;
        }
    }
    // Done?
    int full = 0;
    for (int i = 0; i < 36; i++) if (g_hits[i] >= HITS_NEEDED) full++;
    if (fabsf(g_turn_deg) >= TURNS_NEEDED * 360.0f && full == 36 && g_ns >= 100) finish_swing();
}

void imu_cal_feed(const float acc[3], const float gyr[3], const float mag[3]) {
    uint32_t now = millis();
    float dt = g_last_feed_ms ? (now - g_last_feed_ms) / 1000.0f : 0.1f;
    if (dt > 1.0f) dt = 0.1f;                                 // after a gap
    g_last_feed_ms = now;
    if (g_state == IMU_CAL_LEVEL) feed_level(acc, gyr);
    else if (g_state == IMU_CAL_SWING) feed_swing(acc, gyr, mag, dt);
    else if (g_state == IMU_CAL_DONE && now - g_done_ms > 6000) g_state = IMU_CAL_IDLE;
}

// ── AHRS: Madgwick filter ────────────────────────────────────────────────
// S. Madgwick, "An efficient orientation filter for inertial and
// inertial/magnetic sensor arrays" (2010): the MARG version, gradient
// descent on the accelerometer and magnetometer errors, step size beta.
// q is the orientation of the earth frame (x magnetic north, y west, z up)
// relative to the boat axes. Checked offline against a simulated boat
// (heading, pitch, roll exact; noise cut by 6-14x).
static float g_q[4] = {1, 0, 0, 0};
static uint32_t g_ahrs_start_ms = 0;
static ImuAttitude g_out = {NAN, NAN, NAN, NAN};
static const float BETA        = 0.05f;   // trust in accelerometer / magnetometer vs gyro
static const float BETA_START  = 0.1f;    // a little more just after start-up, to take out
static const uint32_t START_MS = 2000;    // what's left of the first readings' noise
// Start-up: the orientation is worked out straight from the average of the
// first readings (up from the accelerometer, north from the magnetometer),
// so the filter starts at the right answer instead of swinging round to it
// from "level, facing north". Nothing is shown until then (0.2 s).
static const int INIT_READINGS = 10;
static int   g_init_n = 0;
static float g_init_acc[3], g_init_mag[3];
// Damping of the outputs (time constants, s): just enough to take out jitter
static const float TAU_TILT = 0.2f, TAU_HDG = 0.25f;
// Rate of turn is shown in °/min, which makes gyro noise look 60 times
// bigger: it's smoothed in two stages (like marine rate-of-turn readouts),
// which takes out far more noise than one stage for the same lag
static const float TAU_ROT = 0.7f;
static float g_rot_stage1 = NAN;

void imu_ahrs_reset() {
    g_q[0] = 1; g_q[1] = g_q[2] = g_q[3] = 0;
    g_ahrs_start_ms = millis();
    g_init_n = 0;
    g_rot_stage1 = NAN;
    memset(g_init_acc, 0, sizeof(g_init_acc));
    memset(g_init_mag, 0, sizeof(g_init_mag));
    g_out.heading_deg = g_out.pitch_rad = g_out.roll_rad = g_out.rot_rad_s = NAN;
}

// The orientation from one up and one magnetic field reading (boat axes).
// q's rotation matrix has the earth's axes (north, west, up) as its rows, in
// boat axes: build that matrix, then turn it into a quaternion. Checked
// offline: within the readings' noise of the true heading, pitch and roll.
static bool ahrs_init_from(const float acc[3], const float mag[3]) {
    float up[3] = {acc[0], acc[1], acc[2]};
    if (!norm3(up)) return false;
    float d = dot3(mag, up), n[3];
    for (int i = 0; i < 3; i++) n[i] = mag[i] - d * up[i];
    if (!norm3(n)) return false;
    float w[3];
    cross3(up, n, w);                                       // west = up x north
    const float M[3][3] = {{n[0], n[1], n[2]}, {w[0], w[1], w[2]}, {up[0], up[1], up[2]}};
    float q0, q1, q2, q3, tr = M[0][0] + M[1][1] + M[2][2];
    if (tr > 0) {
        float s = 0.5f / sqrtf(tr + 1.0f);
        q0 = 0.25f / s; q1 = (M[2][1] - M[1][2]) * s; q2 = (M[0][2] - M[2][0]) * s; q3 = (M[1][0] - M[0][1]) * s;
    } else if (M[0][0] > M[1][1] && M[0][0] > M[2][2]) {
        float s = 2.0f * sqrtf(1.0f + M[0][0] - M[1][1] - M[2][2]);
        q0 = (M[2][1] - M[1][2]) / s; q1 = 0.25f * s; q2 = (M[0][1] + M[1][0]) / s; q3 = (M[0][2] + M[2][0]) / s;
    } else if (M[1][1] > M[2][2]) {
        float s = 2.0f * sqrtf(1.0f + M[1][1] - M[0][0] - M[2][2]);
        q0 = (M[0][2] - M[2][0]) / s; q1 = (M[0][1] + M[1][0]) / s; q2 = 0.25f * s; q3 = (M[1][2] + M[2][1]) / s;
    } else {
        float s = 2.0f * sqrtf(1.0f + M[2][2] - M[0][0] - M[1][1]);
        q0 = (M[1][0] - M[0][1]) / s; q1 = (M[0][2] + M[2][0]) / s; q2 = (M[1][2] + M[2][1]) / s; q3 = 0.25f * s;
    }
    float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (!(qn > 0) || !isfinite(qn)) return false;
    g_q[0] = q0 / qn; g_q[1] = q1 / qn; g_q[2] = q2 / qn; g_q[3] = q3 / qn;
    return true;
}

static void madgwick(float gx, float gy, float gz, float ax, float ay, float az,
                     float mx, float my, float mz, float dt, float beta) {
    float q0 = g_q[0], q1 = g_q[1], q2 = g_q[2], q3 = g_q[3];
    // Rate of change of the quaternion from the gyro
    float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);
    float an = sqrtf(ax * ax + ay * ay + az * az), mn = sqrtf(mx * mx + my * my + mz * mz);
    if (an > 1e-3f && mn > 1e-3f) {
        ax /= an; ay /= an; az /= an;
        mx /= mn; my /= mn; mz /= mn;
        float _2q0mx = 2 * q0 * mx, _2q0my = 2 * q0 * my, _2q0mz = 2 * q0 * mz, _2q1mx = 2 * q1 * mx;
        float _2q0 = 2 * q0, _2q1 = 2 * q1, _2q2 = 2 * q2, _2q3 = 2 * q3;
        float _2q0q2 = 2 * q0 * q2, _2q2q3 = 2 * q2 * q3;
        float q0q0 = q0 * q0, q0q1 = q0 * q1, q0q2 = q0 * q2, q0q3 = q0 * q3, q1q1 = q1 * q1;
        float q1q2 = q1 * q2, q1q3 = q1 * q3, q2q2 = q2 * q2, q2q3 = q2 * q3, q3q3 = q3 * q3;
        // Earth's field as the filter sees it: horizontal (bx) and vertical (bz)
        float hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
        float hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
        float _2bx = sqrtf(hx * hx + hy * hy);
        float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
        float _4bx = 2 * _2bx, _4bz = 2 * _2bz;
        // Gradient of the error
        float s0 = -_2q2 * (2 * q1q3 - _2q0q2 - ax) + _2q1 * (2 * q0q1 + _2q2q3 - ay)
                   - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
                   + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
                   + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s1 = _2q3 * (2 * q1q3 - _2q0q2 - ax) + _2q0 * (2 * q0q1 + _2q2q3 - ay)
                   - 4 * q1 * (1 - 2 * q1q1 - 2 * q2q2 - az)
                   + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
                   + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
                   + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s2 = -_2q0 * (2 * q1q3 - _2q0q2 - ax) + _2q3 * (2 * q0q1 + _2q2q3 - ay)
                   - 4 * q2 * (1 - 2 * q1q1 - 2 * q2q2 - az)
                   + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
                   + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
                   + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s3 = _2q1 * (2 * q1q3 - _2q0q2 - ax) + _2q2 * (2 * q0q1 + _2q2q3 - ay)
                   + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
                   + (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
                   + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        if (sn > 0) {
            qDot1 -= beta * s0 / sn; qDot2 -= beta * s1 / sn;
            qDot3 -= beta * s2 / sn; qDot4 -= beta * s3 / sn;
        }
    }
    q0 += qDot1 * dt; q1 += qDot2 * dt; q2 += qDot3 * dt; q3 += qDot4 * dt;
    float n = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (!(n > 0) || !isfinite(n)) { imu_ahrs_reset(); return; }
    g_q[0] = q0 / n; g_q[1] = q1 / n; g_q[2] = q2 / n; g_q[3] = q3 / n;
}

static float damp(float prev, float now, float dt, float tau) {
    if (isnan(prev)) return now;
    return prev + (1.0f - expf(-dt / tau)) * (now - prev);
}

void imu_ahrs_update(const float acc[3], const float gyr[3], const float mag[3], float dt) {
    if (!(dt > 0) || dt > 0.5f) dt = 0.02f;                  // first reading, or after a gap
    Frame fr = make_frame(g_saved);
    // Gyro less its zero (from the level step)
    float w[3] = {gyr[0], gyr[1], gyr[2]};
    if (g_saved.level_ok) for (int i = 0; i < 3; i++) w[i] -= g_saved.gyro_bias[i];
    // Compass calibration on the magnetometer: its level part corrected (hard
    // and soft iron, 2D), the vertical part as it is
    float mf = dot3(mag, fr.fwd), ms = dot3(mag, fr.stbd), mu = dot3(mag, fr.up);
    if (g_saved.mag_ok) apply_soft(g_saved, mf, ms, &mf, &ms);
    float m[3];
    for (int i = 0; i < 3; i++) m[i] = mf * fr.fwd[i] + ms * fr.stbd[i] + mu * fr.up[i];

    // Start-up: average the first readings, then start the filter from them
    bool first = false;
    if (g_init_n < INIT_READINGS) {
        for (int i = 0; i < 3; i++) { g_init_acc[i] += acc[i]; g_init_mag[i] += m[i]; }
        if (++g_init_n < INIT_READINGS) return;
        if (!ahrs_init_from(g_init_acc, g_init_mag)) { imu_ahrs_reset(); return; }
        g_ahrs_start_ms = millis();
        first = true;
    } else {
        bool settling = millis() - g_ahrs_start_ms < START_MS;
        madgwick(w[0], w[1], w[2], acc[0], acc[1], acc[2], m[0], m[1], m[2], dt, settling ? BETA_START : BETA);
    }

    // Outputs. Up and magnetic north as the filter has them, in boat axes
    const float q0 = g_q[0], q1 = g_q[1], q2 = g_q[2], q3 = g_q[3];
    float up[3] = {2 * (q1 * q3 - q0 * q2), 2 * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3};
    float north[3] = {1 - 2 * (q2 * q2 + q3 * q3), 2 * (q1 * q2 - q0 * q3), 2 * (q0 * q2 + q1 * q3)};
    // Pitch and roll against the level reference
    float pitch = asinf(fmaxf(-1.0f, fminf(1.0f, dot3(up, fr.fwd))));
    float roll  = asinf(fmaxf(-1.0f, fminf(1.0f, -dot3(up, fr.stbd))));
    // Heading: the bow's angle from north, clockwise, in the horizontal
    float d = dot3(north, up), nh[3];
    for (int i = 0; i < 3; i++) nh[i] = north[i] - d * up[i];
    float heading = NAN;
    if (norm3(nh)) {
        float east[3];
        cross3(nh, up, east);
        heading = wrap360(atan2f(dot3(fr.fwd, east), dot3(fr.fwd, nh)) * RAD2DEG + g_saved.hdg_offset);
    }
    float rot = -dot3(w, up);                                // to starboard +

    // Light damping, starting from the first values
    if (first) {
        g_out.pitch_rad = pitch; g_out.roll_rad = roll; g_out.heading_deg = heading; g_out.rot_rad_s = rot;
        g_rot_stage1 = rot;
        return;
    }
    g_out.pitch_rad = damp(g_out.pitch_rad, pitch, dt, TAU_TILT);
    g_out.roll_rad  = damp(g_out.roll_rad, roll, dt, TAU_TILT);
    g_rot_stage1 = damp(g_rot_stage1, rot, dt, TAU_ROT);
    g_out.rot_rad_s = damp(g_out.rot_rad_s, g_rot_stage1, dt, TAU_ROT);
    if (isnan(heading)) return;
    if (isnan(g_out.heading_deg)) g_out.heading_deg = heading;
    else {                                                   // the short way round
        float k = 1.0f - expf(-dt / TAU_HDG);
        g_out.heading_deg = wrap360(g_out.heading_deg + k * wrap180(heading - g_out.heading_deg));
    }
}

ImuAttitude imu_ahrs_get() { return g_out; }

// ── Control ──────────────────────────────────────────────────────────────
void imu_cal_begin() {
    memset(&g_saved, 0, sizeof(g_saved));
    Preferences p;
    if (p.begin(PREFS_NS, true)) {
        SavedCal c;
        if (p.getBytes("cal", &c, sizeof(c)) == sizeof(c) && c.magic == CAL_MAGIC) g_saved = c;
        p.end();
    }
    g_saved.magic = CAL_MAGIC;
    imu_ahrs_reset();
    Serial.printf("[IMU CAL] level %s, compass %s (spread %.1f%%), heading offset %.1f\n",
                  g_saved.level_ok ? "saved" : "not set", g_saved.mag_ok ? "saved" : "not set",
                  g_saved.err_pct, g_saved.hdg_offset);
}

static void persist() {
    Preferences p;
    if (p.begin(PREFS_NS, false)) { p.putBytes("cal", &g_saved, sizeof(g_saved)); p.end(); }
    imu_ahrs_reset();                     // the calibration changed: settle on it again
}

static bool have_sensor() {
    if (imu_source() != IMU_SRC_NONE) return true;
    fail("No motion sensor is switched on: choose ICM20948 (or Demonstration) under I2C on the Data Setup page.");
    return false;
}
void imu_cal_start_level() {
    if (have_sensor()) enter_level();
}
void imu_cal_start_compass() {
    if (!have_sensor()) return;
    g_work = g_saved;          // the saved level (if any) and heading offset
    g_work.mag_ok = 0;
    enter_swing();
}
void imu_cal_retry() {
    if (have_sensor()) enter_swing();
}
void imu_cal_save() {
    if (g_state != IMU_CAL_REVIEW) return;
    // Only the compass part: the level may have changed since
    g_saved.mag_ok = 1;
    memcpy(g_saved.c, g_work.c, sizeof(g_saved.c));
    memcpy(g_saved.W, g_work.W, sizeof(g_saved.W));
    g_saved.radius = g_work.radius;
    g_saved.err_pct = g_work.err_pct;
    persist();
    g_state = IMU_CAL_IDLE;
    Serial.printf("[IMU CAL] Compass saved: field %.1f uT, spread %.1f%%\n", g_saved.radius, g_saved.err_pct);
}
void imu_cal_cancel() { g_state = IMU_CAL_IDLE; }
void imu_cal_clear_level() {
    g_saved.level_ok = 0;
    memset(g_saved.up, 0, sizeof(g_saved.up));
    memset(g_saved.gyro_bias, 0, sizeof(g_saved.gyro_bias));
    persist();
}
void imu_cal_clear_compass() {
    g_saved.mag_ok = 0;
    memset(g_saved.c, 0, sizeof(g_saved.c));
    memset(g_saved.W, 0, sizeof(g_saved.W));
    g_saved.radius = 0;
    g_saved.err_pct = 0;
    persist();
}
void imu_cal_clear_all() {
    g_state = IMU_CAL_IDLE;
    imu_cal_clear_level();
    imu_cal_clear_compass();
}
void imu_cal_set_heading_offset(float deg) {
    if (!isfinite(deg)) return;
    g_saved.hdg_offset = wrap180(deg);
    g_work.hdg_offset = g_saved.hdg_offset;
    persist();
}
bool imu_cal_is_saved() { return g_saved.mag_ok; }
bool imu_cal_level_saved() { return g_saved.level_ok; }
ImuCalState imu_cal_state() { return g_state; }

void imu_cal_view(ImuCalView* v) {
    memset(v, 0, sizeof(*v));
    v->state = g_state;
    v->title = g_title; v->text = g_text; v->hint = g_hint;
    v->quality = "";
    switch (g_state) {
        case IMU_CAL_LEVEL: case IMU_CAL_DONE: v->step = 1; break;
        case IMU_CAL_SWING: v->step = 2; break;
        case IMU_CAL_REVIEW: case IMU_CAL_FAILED: v->step = 3; break;
        default: v->step = 0; break;
    }
    v->level_saved = g_saved.level_ok;
    v->compass_saved = g_saved.mag_ok;
    v->compass_err_pct = g_saved.err_pct;
    v->level_pct = g_state == IMU_CAL_LEVEL ? g_lvl_n * 100 / LEVEL_READINGS : g_state == IMU_CAL_DONE ? 100 : 0;
    v->turns = fabsf(g_turn_deg) / 360.0f;
    for (int i = 0; i < 36; i++) {
        v->sector_hits[i] = g_hits[i];
        if (g_hits[i] >= HITS_NEEDED) v->sectors++;
    }
    v->angle_deg = g_yaw_deg;
    // Progress of the job running: level, or the compass (circles are 95%)
    float swing = 0.5f * fminf(v->turns / TURNS_NEEDED, 1.0f) + 0.5f * v->sectors / 36.0f;
    if (g_state == IMU_CAL_LEVEL || g_state == IMU_CAL_DONE) v->progress = v->level_pct;
    else if (g_state == IMU_CAL_SWING) v->progress = (int)(swing * 95.0f);
    else if (g_state == IMU_CAL_REVIEW) v->progress = 100;
    if (g_fit_ok) {
        v->fit_err_pct = g_fit_err;
        v->dev_before_deg = g_dev_before;
        v->dev_after_deg = g_dev_after;
        v->quality = g_fit_err < 3 ? "Good" : g_fit_err < 6 ? "Fair" : "Poor";
    }
}

int imu_cal_sample_count() { return g_ns; }
void imu_cal_sample(int i, float* x, float* y) {
    if (i < 0 || i >= g_ns) { *x = *y = NAN; return; }
    *x = g_sx[i]; *y = g_sy[i];
}
bool imu_cal_fit(float c[2], float W[2][2], float* radius) {
    if (!g_fit_ok) return false;
    memcpy(c, g_work.c, sizeof(g_work.c));
    memcpy(W, g_work.W, sizeof(g_work.W));
    *radius = g_work.radius;
    return true;
}

// ── Web page ─────────────────────────────────────────────────────────────
static String json_escape(const char* s) {
    String o;
    for (; *s; s++) {
        if (*s == '"' || *s == '\\') { o += '\\'; o += *s; }
        else if ((uint8_t)*s < 0x20) o += ' ';
        else o += *s;
    }
    return o;
}

static String status_json() {
    ImuCalView v;
    imu_cal_view(&v);
    String j;
    j.reserve(6000);
    j += "{\"state\":"; j += (int)v.state;
    j += ",\"step\":"; j += v.step;
    j += ",\"title\":\""; j += json_escape(v.title); j += '"';
    j += ",\"text\":\""; j += json_escape(v.text); j += '"';
    j += ",\"hint\":\""; j += json_escape(v.hint); j += '"';
    j += ",\"progress\":"; j += v.progress;
    j += ",\"level\":"; j += v.level_pct;
    j += ",\"turns\":"; j += String(v.turns, 2);
    j += ",\"sectors\":"; j += v.sectors;
    j += ",\"angle\":"; j += String(v.angle_deg, 1);
    j += ",\"hits\":\"";
    for (int i = 0; i < 36; i++) j += (char)('0' + (v.sector_hits[i] >= 2 ? 2 : v.sector_hits[i]));
    j += '"';
    j += ",\"source\":"; j += (int)imu_source();
    // Readings for the plot (at most ~300)
    int n = imu_cal_sample_count(), step = n > 300 ? (n + 299) / 300 : 1;
    j += ",\"pts\":[";
    bool first = true;
    for (int i = 0; i < n; i += step) {
        float x, y;
        imu_cal_sample(i, &x, &y);
        if (!first) j += ',';
        first = false;
        j += '['; j += String(x, 1); j += ','; j += String(y, 1); j += ']';
    }
    j += ']';
    float c[2], W[2][2], R;
    if (imu_cal_fit(c, W, &R)) {
        char b[220];
        snprintf(b, sizeof(b), ",\"fit\":{\"c\":[%.2f,%.2f],\"W\":[%.4f,%.4f,%.4f,%.4f],\"r\":%.2f,\"err\":%.2f,"
                 "\"before\":%.1f,\"after\":%.1f,\"q\":\"%s\"}",
                 c[0], c[1], W[0][0], W[0][1], W[1][0], W[1][1], R, v.fit_err_pct, v.dev_before_deg,
                 v.dev_after_deg, v.quality);
        j += b;
    }
    char b[200];
    float tilt = g_saved.level_ok ? acosf(fmaxf(-1.0f, fminf(1.0f, g_saved.up[2]))) * RAD2DEG : 0;
    snprintf(b, sizeof(b), ",\"saved\":{\"level\":%d,\"tilt\":%.1f,\"mag\":%d,\"r\":%.1f,\"err\":%.1f,\"off\":%.1f}}",
             g_saved.level_ok, tilt, g_saved.mag_ok, g_saved.radius, g_saved.err_pct, g_saved.hdg_offset);
    j += b;
    return j;
}

// Pictures for each step, as SVG
static const char SVG_LEVEL[] PROGMEM =
    "<svg viewBox='0 0 300 170' width='300' height='170'>"
    "<rect x='0' y='120' width='300' height='50' fill='#cfe6f7'/>"
    "<path d='M40 95 L260 95 L235 130 L70 130 Z' fill='#fff' stroke='#345' stroke-width='3'/>"
    "<rect x='120' y='60' width='70' height='35' fill='#fff' stroke='#345' stroke-width='3'/>"
    "<line x1='150' y1='20' x2='150' y2='60' stroke='#345' stroke-width='3'/>"
    "<rect x='95' y='138' width='110' height='22' rx='11' fill='#e8f5e9' stroke='#2e7d32' stroke-width='2'/>"
    "<circle cx='150' cy='149' r='7' fill='#43a047'/>"
    "<line x1='138' y1='140' x2='138' y2='158' stroke='#2e7d32'/><line x1='162' y1='140' x2='162' y2='158' stroke='#2e7d32'/>"
    "<text x='150' y='14' text-anchor='middle' font-size='13' fill='#345'>moored, calm, nobody moving</text>"
    "</svg>";

static const char SVG_SWING[] PROGMEM =
    "<svg viewBox='0 0 220 220' width='220' height='220'>"
    "<defs><marker id='ar' markerWidth='8' markerHeight='8' refX='4' refY='4' orient='auto'>"
    "<path d='M0,0 L8,4 L0,8 Z' fill='#1565c0'/></marker></defs>"
    "<rect x='0' y='0' width='220' height='220' fill='#cfe6f7'/>"
    "<circle cx='110' cy='110' r='75' fill='none' stroke='#1565c0' stroke-width='3' stroke-dasharray='10 6'/>"
    "<path d='M110 35 A75 75 0 0 1 185 110' fill='none' stroke='#1565c0' stroke-width='3' marker-end='url(#ar)'/>"
    "<path d='M110 185 A75 75 0 0 1 35 110' fill='none' stroke='#1565c0' stroke-width='3' marker-end='url(#ar)'/>"
    "<g transform='translate(185 110) rotate(180)'><path d='M0 -14 L7 4 L0 10 L-7 4 Z' fill='#fff' stroke='#345' stroke-width='2'/></g>"
    "<text x='110' y='105' text-anchor='middle' font-size='13' fill='#345'>2 slow circles</text>"
    "<text x='110' y='122' text-anchor='middle' font-size='13' fill='#345'>2+ minutes each</text>"
    "</svg>";

static void handle_page(WebServer& server) {
    String html;
    html.reserve(12000);
    html += "<html><head><meta name='viewport' content='width=device-width, initial-scale=1'>";
    html += web_page_style();
    html += "<title>IMU Calibration</title><style>"
            ".steps{display:flex;gap:8px;margin:10px 0}.steps div{flex:1;padding:6px;border-radius:6px;background:#eef1f7;color:#888;text-align:center;font-size:0.9em}"
            ".steps div.on{background:#1565c0;color:#fff}.steps div.done{background:#c8e6c9;color:#2e7d32}"
            ".bar{height:18px;background:#e6e9f2;border-radius:9px;overflow:hidden}.bar div{height:100%;background:#43a047;width:0}"
            ".plots{display:flex;gap:10px;flex-wrap:wrap;justify-content:center}.plots figure{margin:0;text-align:center}"
            "canvas{background:#fff;border:1px solid #dde}#hint{color:#c62828;font-weight:bold;min-height:1.2em}"
            ".pic{text-align:center;margin:8px 0}"
            "</style></head><body><div class='container'>";
    html += "<h2>IMU Calibration</h2>";
    html += "<p style='color:#666;font-size:0.9em'>For the I2C motion sensor's heading, pitch, roll and rate of turn. "
            "Set how the sensor is mounted first (I2C on the <a href='/data'>Data Setup</a> page), and keep it away from steel, "
            "motors, speakers and wiring carrying heavy current. The steps also show on the display, so the helmsman can follow them.</p>";
    html += "<p style='color:#666;font-size:0.9em'>Level and compass are calibrated separately and can be done at different times: "
            "level at the dock, the compass later, out on the water. Each is saved on its own.</p>";
    html += "<div class='steps'>"
            "<div id='s1'><b>Level &amp; still</b><br><span id='lv'></span><br>"
              "<button class='tab-btn' id='bLevel' onclick=\"cmd('level')\" style='margin-top:6px'>Calibrate level</button></div>"
            "<div id='s2'><b>Compass</b> (two slow circles, then check &amp; save)<br><span id='cp'></span><br>"
              "<button class='tab-btn' id='bCompass' onclick=\"cmd('compass')\" style='margin-top:6px'>Calibrate compass</button></div>"
            "</div>";
    html += "<h3 id='title' style='margin:6px 0'>Ready</h3>";
    html += "<p id='text'>Press Start, then follow the steps here or on the display.</p>";
    html += "<p id='hint'></p>";
    html += "<div class='bar'><div id='bar'></div></div><p id='prog' style='text-align:center;margin:4px 0 10px'></p>";
    html += "<div class='pic' id='pic1' style='display:none'>"; html += FPSTR(SVG_LEVEL); html += "</div>";
    html += "<div class='pic' id='pic2' style='display:none'>"; html += FPSTR(SVG_SWING);
    html += "<svg id='ring' viewBox='0 0 220 220' width='220' height='220'></svg></div>";
    html += "<div class='plots'>"
            "<figure><canvas id='raw' width='300' height='300'></canvas><figcaption>Before: levelled readings (red) and fitted ellipse</figcaption></figure>"
            "<figure><canvas id='cal' width='300' height='300'></canvas><figcaption>After: calibrated (green) on a circle</figcaption></figure></div>";
    html += "<div style='text-align:center;margin:14px 0'>"
            "<button class='tab-btn' id='bSave' onclick=\"cmd('save')\" style='display:none'>Save</button>  "
            "<button class='tab-btn' id='bRetry' onclick=\"cmd('retry')\" style='display:none'>Retry circles</button> "
            "<button class='tab-btn' id='bCancel' onclick=\"cmd('cancel')\" style='display:none'>Cancel</button></div>";
    html += "<h3 style='margin-top:20px;border-top:1px solid #e6e9f2;padding-top:12px'>Settings</h3>";
    html += "<div class='form-row'><label>Heading offset (&deg;):</label><input id='off' type='number' step='0.1' style='width:90px'> "
            "<button class='tab-btn' onclick=\"cmd('offset','&o='+document.getElementById('off').value)\">Set</button></div>";
    html += "<p style='color:#888;font-size:0.85em'>Added to the heading if the sensor isn't exactly fore and aft: "
            "compare with a known heading (a transit, or a calibrated compass) and enter the difference.</p>";
    html += "<div style='text-align:center'>"
            "<button class='tab-btn' onclick=\"if(confirm('Forget the saved level?'))cmd('clear_level')\">Clear level</button> "
            "<button class='tab-btn' onclick=\"if(confirm('Forget the saved compass calibration?'))cmd('clear_compass')\">Clear compass</button></div>";
    html += "<p style='text-align:center;margin-top:14px'><a href='/data'>Back to Data Setup</a></p>";
    html += "<script>"
            "var offSet=false;"
            "function cmd(c,x){fetch('/imu-cal/cmd?c='+c+(x||''),{method:'POST'}).then(poll);}"
            "function ring(d){var s='',cx=110,cy=110;"
              "for(var i=0;i<36;i++){var a0=(i*10-90)*Math.PI/180,a1=((i+1)*10-91)*Math.PI/180,r0=88,r1=104;"
                "var p=[[cx+r1*Math.cos(a0),cy+r1*Math.sin(a0)],[cx+r1*Math.cos(a1),cy+r1*Math.sin(a1)],[cx+r0*Math.cos(a1),cy+r0*Math.sin(a1)],[cx+r0*Math.cos(a0),cy+r0*Math.sin(a0)]];"
                "var c=d.hits[i]=='2'?'#43a047':d.hits[i]=='1'?'#a5d6a7':'#e0e0e0';"
                "s+=\"<path d='M\"+p[0]+\" A\"+r1+\",\"+r1+\" 0 0 1 \"+p[1]+\" L\"+p[2]+\" A\"+r0+\",\"+r0+\" 0 0 0 \"+p[3]+\" Z' fill='\"+c+\"'/>\";}"
              "var a=(d.angle-90)*Math.PI/180;"
              "s+=\"<g transform='translate(\"+(cx+70*Math.cos(a))+\" \"+(cy+70*Math.sin(a))+\") rotate(\"+(d.angle+90)+\")'><path d='M0 -12 L6 4 L0 9 L-6 4 Z' fill='#1565c0'/></g>\";"
              "s+=\"<text x='110' y='106' text-anchor='middle' font-size='22' fill='#1565c0'>\"+d.turns.toFixed(1)+\" / 2</text>\";"
              "s+=\"<text x='110' y='126' text-anchor='middle' font-size='12' fill='#555'>turns, \"+d.sectors+\"/36 headings</text>\";"
              "document.getElementById('ring').innerHTML=s;}"
            "function plot(id,pts,col,f,cal){var cv=document.getElementById(id),g=cv.getContext('2d');g.clearRect(0,0,300,300);"
              "var P=pts;if(cal&&f)P=pts.map(function(p){var x=p[0]-f.c[0],y=p[1]-f.c[1];return[f.W[0]*x+f.W[1]*y,f.W[2]*x+f.W[3]*y];});"
              "var m=10;P.forEach(function(p){m=Math.max(m,Math.abs(p[0]),Math.abs(p[1]));});if(f&&!cal)m=Math.max(m,Math.abs(f.c[0])+f.r*1.6,Math.abs(f.c[1])+f.r*1.6);m*=1.1;"
              "var k=140/m,X=function(x){return 150+x*k},Y=function(y){return 150-y*k};"
              "g.strokeStyle='#ccc';g.beginPath();g.moveTo(0,150);g.lineTo(300,150);g.moveTo(150,0);g.lineTo(150,300);g.stroke();"
              "g.fillStyle='#888';g.font='11px sans-serif';g.fillText('fwd +'+Math.round(m)+' uT',220,145);g.fillText('stbd',155,12);"
              "if(f){g.strokeStyle=cal?'#2e7d32':'#c62828';g.setLineDash([5,4]);g.beginPath();"
                "for(var t=0;t<=64;t++){var a=t/64*2*Math.PI,u=f.r*Math.cos(a),v=f.r*Math.sin(a),x,y;"
                  "if(cal){x=u;y=v;}else{var d=f.W[0]*f.W[3]-f.W[1]*f.W[2];x=f.c[0]+(f.W[3]*u-f.W[1]*v)/d;y=f.c[1]+(-f.W[2]*u+f.W[0]*v)/d;}"
                  "if(t)g.lineTo(X(x),Y(y));else g.moveTo(X(x),Y(y));}g.stroke();g.setLineDash([]);}"
              "g.fillStyle=col;P.forEach(function(p){g.fillRect(X(p[0])-1.5,Y(p[1])-1.5,3,3);});}"
            "function poll(){fetch('/imu-cal/status').then(function(r){return r.json();}).then(function(d){"
              "var sv=d.saved,ok='color:#2e7d32;font-weight:bold',no='color:#c62828';"
              "var lv=document.getElementById('lv'),cp=document.getElementById('cp');"
              "lv.textContent=sv.level?'Calibrated (sensor '+sv.tilt.toFixed(1)+'\\u00b0 off level)':'Not calibrated';lv.style.cssText=sv.level?ok:no;"
              "cp.textContent=sv.mag?'Calibrated (fit spread '+sv.err.toFixed(1)+'%, field '+sv.r.toFixed(0)+' uT)':'Not calibrated';cp.style.cssText=sv.mag?ok:no;"
              "if(!offSet){document.getElementById('off').value=sv.off;offSet=true;}"
              "var idle=d.state==0;"
              "document.getElementById('title').textContent=idle?'Ready':d.title;"
              "document.getElementById('text').textContent=idle?(d.source==0?'Switch on the I2C sensor on the Data Setup page first.':'Choose what to calibrate, then follow the steps here or on the display.'):d.text;"
              "document.getElementById('hint').textContent=d.hint;"
              "document.getElementById('bar').style.width=(idle?0:d.progress)+'%';"
              "document.getElementById('prog').textContent=idle?'':(d.step==1?'Holding still: '+d.level+'%':d.step==2?d.turns.toFixed(1)+' of 2 turns, '+d.sectors+' of 36 headings':'')+'  ('+d.progress+'% done)';"
              "document.getElementById('s1').className=d.step==1&&!idle?'on':'';"
              "document.getElementById('s2').className=d.step>=2&&!idle?'on':'';"
              "document.getElementById('pic1').style.display=d.step==1?'':'none';"
              "document.getElementById('pic2').style.display=d.step==2?'':'none';"
              "if(d.step==2)ring(d);"
              "document.getElementById('bLevel').style.display=idle?'':'none';"
              "document.getElementById('bCompass').style.display=idle?'':'none';"
              "document.getElementById('bSave').style.display=d.state==3?'':'none';"
              "document.getElementById('bRetry').style.display=d.state==3||d.state==4?'':'none';"
              "document.getElementById('bCancel').style.display=idle?'none':'';"
              "document.getElementById('bCancel').textContent=d.state==4||d.state==5?'Close':'Cancel';"
              "plot('raw',d.pts,'#c62828',d.fit,false);plot('cal',d.fit?d.pts:[],'#2e7d32',d.fit,true);"
            "}).catch(function(){});}"
            "poll();setInterval(poll,700);"
            "</script>";
    html += "</div></body></html>";
    server.send(200, "text/html", html);
}

void imu_cal_register_routes(WebServer& server) {
    server.on("/imu-cal", HTTP_GET, [&server]() { handle_page(server); });
    server.on("/imu-cal/status", HTTP_GET, [&server]() {
        server.send(200, "application/json", status_json());
    });
    server.on("/imu-cal/cmd", HTTP_POST, [&server]() {
        String c = server.arg("c");
        if (c == "level") imu_cal_start_level();
        else if (c == "compass") imu_cal_start_compass();
        else if (c == "save") imu_cal_save();
        else if (c == "retry") imu_cal_retry();
        else if (c == "cancel") imu_cal_cancel();
        else if (c == "clear_level") imu_cal_clear_level();
        else if (c == "clear_compass") imu_cal_clear_compass();
        else if (c == "offset") imu_cal_set_heading_offset(server.arg("o").toFloat());
        server.send(200, "application/json", "{\"ok\":true}");
    });
}
