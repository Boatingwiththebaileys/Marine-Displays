// stw_calibration.cpp — calibration of the NMEA 0183 water speed (see the header)

#include "stw_calibration.h"
#include "imu_calibration.h"
#include "imu_i2c.h"
#include "n2k_gateway.h"
#include "nmea0183.h"
#include "nmea0183_fields.h"
#include "nmea2000_config.h"
#include "nmea_demo.h"
#include "signalk_config.h"
#include "unit_convert.h"
#include <Preferences.h>

// ── Saved table ──────────────────────────────────────────────────────────
struct SavedStw { uint32_t magic; StwCurve curve; };
static const uint32_t STW_MAGIC = 0x31575453;   // "STW1"
static const char* PREFS_NS = "stwcal";

static StwCurve g_curve = {};                   // in use. Read on the reader's task, so copied under a lock
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t g_rev = 1;

static void use_curve(const StwCurve& c) {
    portENTER_CRITICAL(&g_mux);
    g_curve = c;
    portEXIT_CRITICAL(&g_mux);
    g_rev++;
}

StwCurve stw_cal_saved() {
    portENTER_CRITICAL(&g_mux);
    StwCurve c = g_curve;
    portEXIT_CRITICAL(&g_mux);
    return c;
}
uint32_t stw_cal_revision() { return g_rev; }

void stw_cal_begin() {
    SavedStw s;
    Preferences p;
    if (!p.begin(PREFS_NS, true)) return;       // never saved
    const bool ok = p.getBytes("cal", &s, sizeof(s)) == sizeof(s) && s.magic == STW_MAGIC &&
                    !stw_curve_problem(s.curve.p, s.curve.n);
    p.end();
    if (!ok) return;
    use_curve(s.curve);
    Serial.printf("[STW] Water speed calibration: %d points, %s\n", s.curve.n, s.curve.on ? "on" : "off");
}

void stw_cal_store(const StwCurve& c) {
    SavedStw s = {STW_MAGIC, c};
    Preferences p;
    if (!p.begin(PREFS_NS, false)) { Serial.println("[STW] ERROR: could not save"); return; }
    p.putBytes("cal", &s, sizeof(s));
    p.end();
}

const char* stw_cal_save_curve(const StwCurve& c) {
    if (const char* why = stw_curve_problem(c.p, c.n)) return why;
    stw_cal_store(c);
    use_curve(c);
    Serial.printf("[STW] Saved: %d points, %s\n", c.n, c.on ? "on" : "off");
    return nullptr;
}

// ── Readings ─────────────────────────────────────────────────────────────
static const uint32_t FRESH_MS = 3000;
static volatile float    g_raw[STW_SOURCES];
static volatile uint32_t g_raw_ms[STW_SOURCES];     // 0 = never

float stw_cal_correct(StwSource source, float raw) {
    g_raw[source] = raw;
    g_raw_ms[source] = millis() | 1;
    const StwCurve c = stw_cal_saved();
    return c.on ? stw_curve_eval(c, raw) : raw;
}

static float fresh(int id) { return get_fresh_value_by_path(String(id), FRESH_MS); }

// Compass headings that can be used. Demonstration data is only compared with
// demonstration data. Each is NAN if there's nothing recent.
static const int HEADINGS = 7;
static float heading_from(int k) {
    const bool demo = nmea0183_settings().port == NMEA0183_PORT_DEMO;
    switch (k) {
        case 0: return fresh(N0183_ID_HDT);
        case 1: return fresh(N0183_ID_HDG);
        case 2: return fresh(N0183_ID_HDM);
        case 3: return fresh(N0183_ID_VHW_HDG_T);
        case 4: return fresh(N0183_ID_VHW_HDG_M);
        case 5: return n2k_demo_selected() == demo ? fresh(N2K_HEADING) : NAN;
        case 6: // An uncalibrated compass would only get in the way
            return !demo && imu_source() == IMU_SRC_ICM20948 && imu_active() && imu_cal_is_saved()
                       ? imu_ahrs_get().heading_deg : NAN;
    }
    return NAN;
}
static int g_hdg_from = -1;     // an automatic calibration keeps to one compass

StwLive stw_cal_live() {
    StwLive v = {NAN, NAN, NAN, NAN};
    for (int s = 0; s < STW_SOURCES && isnan(v.raw); s++) {
        const uint32_t ms = g_raw_ms[s];        // before the clock: the reader may update it
        if (ms && millis() - ms < FRESH_MS) v.raw = g_raw[s];
    }
    const bool n2k = n2k_demo_selected() == (nmea0183_settings().port == NMEA0183_PORT_DEMO);
    const int ids[3][2] = {{N0183_ID_RMC_SOG, N0183_ID_RMC_COG}, {N0183_ID_VTG_SOG, N0183_ID_VTG_COG}, {N2K_SOG, N2K_COG}};
    for (int i = 0; i < (n2k ? 3 : 2); i++) {
        const float sog = fresh(ids[i][0]), cog = fresh(ids[i][1]);
        if (isnan(sog) || (isnan(cog) && !isnan(v.sog))) continue;
        v.sog = sog; v.cog = cog;
        if (!isnan(cog)) break;                 // some GPSs send no course when slow: try the next
    }
    if (g_hdg_from >= 0) v.hdg = heading_from(g_hdg_from);
    else for (int k = 0; k < HEADINGS && isnan(v.hdg); k++) v.hdg = heading_from(k);
    return v;
}

bool stw_cal_available() { return g_raw_ms[0] || g_raw_ms[1] || stw_cal_saved().n; }

// ── Automatic calibration ────────────────────────────────────────────────
static const int HOLD_S = 15;                   // steady seconds (readings) for one point
static const int MIN_SPEEDS = 2;                // the fewest that make a curve
static const float MIN_MS = 1.0f * STW_KN;

static StwRunState g_state = STW_RUN_IDLE;
static char g_title[64], g_text[260], g_hint[120];
static StwSample g_win[HOLD_S];                 // the latest readings, oldest first
static int  g_win_n = 0, g_hold = 0;
static StwLegPoint g_out[STW_CAL_MAX_POINTS], g_back[STW_CAL_MAX_POINTS];
static bool g_have[STW_CAL_MAX_POINTS];
static int  g_n = 0;
static StwFit g_fit;
static uint32_t g_next_ms = 0;

static void hint(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_hint, sizeof(g_hint), fmt, ap);
    va_end(ap);
}

static int matched() {
    int m = 0;
    for (int i = 0; i < g_n; i++) m += g_have[i];
    return m;
}

static void clear_window() { g_win_n = 0; g_hold = 0; }

static void enter(StwRunState s, const char* title) {
    g_state = s;
    snprintf(g_title, sizeof(g_title), "%s", title);
    g_text[0] = g_hint[0] = '\0';
    clear_window();
    if (s != STW_RUN_OUT && s != STW_RUN_BACK) nmea_demo_speed_run(0, 0);
}

static void enter_out() {
    g_n = 0;
    g_hdg_from = -1;
    memset(g_have, 0, sizeof(g_have));
    g_fit = {};
    enter(STW_RUN_OUT, "Step 1 of 3: One direction");
    snprintf(g_text, sizeof(g_text), "In open water, steer a steady compass heading. Hold a slow speed until it's recorded, "
             "then go a little faster and hold that. Record 4 or 5 speeds, up to the fastest you use, then press Turn round.");
}

// The heading (or course, with no compass) to steer, as "043°"; "" if not known
static void steer_text(char* b, size_t n, bool back) {
    b[0] = '\0';
    if (g_n == 0) return;
    const bool h = isfinite(g_out[0].hdg);
    if (!h && back) return;                     // the opposite course isn't the opposite heading
    float d = h ? g_out[0].hdg : stw_course(g_out[0].vn, g_out[0].ve);
    if (back) d += 180;
    snprintf(b, n, "%03d\xC2\xB0", (int)lroundf(d) % 360);
}

static void enter_back() {
    enter(STW_RUN_BACK, "Step 2 of 3: The opposite direction");
    char s[12];
    steer_text(s, sizeof(s), true);
    snprintf(g_text, sizeof(g_text), "Turn round and steer the opposite compass heading%s%s. Hold each speed marked on the graph "
             "again until it's recorded, in any order. Steer by the compass, not the GPS course.", s[0] ? ", " : "", s);
}

static void enter_review() {
    g_fit = stw_fit(g_out, g_back, g_have, g_n);
    if (g_fit.problem) {
        enter(STW_RUN_FAILED, "Calibration didn't work");
        snprintf(g_text, sizeof(g_text), "%s", g_fit.problem);
        return;
    }
    enter(STW_RUN_REVIEW, "Step 3 of 3: Check and save");
    float lo = 1e9f, hi = -1e9f;
    for (int i = 0; i < g_fit.curve.n; i++) {
        const float pct = (g_fit.curve.p[i].real / g_fit.curve.p[i].raw - 1) * 100;
        lo = fminf(lo, pct); hi = fmaxf(hi, pct);
    }
    const float cur = hypotf(g_fit.cur_n, g_fit.cur_e);
    snprintf(g_text, sizeof(g_text), "%d speeds compared. The new curve changes the sensor's speed by %+.0f%% to %+.0f%%. "
             "A current of %.1f %s towards %03d\xC2\xB0 was cancelled out.", matched(), lo, hi, convert_speed(cur),
             speed_unit_label(), (int)lroundf(stw_course(g_fit.cur_n, g_fit.cur_e)) % 360);
    if (g_fit.cur_spread > 0.4f * STW_KN)
        hint("The current or heading changed during the run. Try again nearer slack water.");
}

// One reading a second while a leg is being sailed
static void step(const StwLive& v) {
    const bool back = g_state == STW_RUN_BACK;
    const char* u = speed_unit_label();
    if (isnan(v.raw)) { clear_window(); hint("No water speed from NMEA 0183."); return; }
    if (isnan(v.sog)) { clear_window(); hint("No GPS speed. Is there a position fix?"); return; }
    if (v.raw < MIN_MS || isnan(v.cog)) {
        clear_window();
        hint("Too slow to calibrate. Go faster than %.1f %s.", convert_speed(MIN_MS), u);
        return;
    }
    if (g_hdg_from < 0)                         // keep to the compass it starts with
        for (int k = 0; k < HEADINGS && g_hdg_from < 0; k++) if (!isnan(heading_from(k))) g_hdg_from = k;

    if (g_win_n == HOLD_S) { memmove(g_win, g_win + 1, sizeof(g_win[0]) * (HOLD_S - 1)); g_win_n--; }
    const float c = v.cog / 57.2957795f;
    g_win[g_win_n++] = {v.raw, v.sog * cosf(c), v.sog * sinf(c), v.hdg};
    g_hold = stw_steady_for(g_win, g_win_n);

    const int recent = g_win_n < 3 ? g_win_n : 3;
    const StwSample now = stw_mean(g_win + g_win_n - recent, recent);
    // On the heading of the first point (or opposite to it)? Judged by the
    // compass; the GPS course swings with the current, so it's given more room.
    if (g_n > 0) {
        const float turn = back ? 180 : 0;
        const bool h = isfinite(now.hdg) && isfinite(g_out[0].hdg);
        const float off = h ? stw_angle_diff(now.hdg, g_out[0].hdg + turn)
                            : stw_angle_diff(stw_course(now.vn, now.ve), stw_course(g_out[0].vn, g_out[0].ve) + turn);
        if (fabsf(off) > (h ? 20 : back ? 50 : 30)) {
            char s[12];
            steer_text(s, sizeof(s), back);
            clear_window();
            if (s[0] && fabsf(off) > 90) hint("Turn round to %s.", s);
            else if (s[0]) hint("Steer %s. Come %s %d\xC2\xB0.", s, off > 0 ? "to port" : "to starboard", (int)lroundf(fabsf(off)));
            else hint("Steer the opposite heading to the first leg.");
            return;
        }
    }
    const int same = stw_find(g_out, g_n, now.raw);
    if (!back && same >= 0) {
        g_hold = 0;
        hint(g_n < 4 ? "Recorded %.1f %s. Now a different speed." : "Recorded %.1f %s. Another speed, or press Turn round.",
             convert_speed(g_out[same].raw), u);
        return;
    }
    if (back && (same < 0 || g_have[same])) {   // which speed is wanted: the nearest one left
        g_hold = 0;
        int want = -1;
        for (int i = 0; i < g_n; i++)
            if (!g_have[i] && (want < 0 || fabsf(g_out[i].raw - now.raw) < fabsf(g_out[want].raw - now.raw))) want = i;
        if (want >= 0) hint("%s to %.1f %s on the sensor.", g_out[want].raw > now.raw ? "Speed up" : "Slow down",
                            convert_speed(g_out[want].raw), u);
        return;
    }
    if (g_hold < HOLD_S) { hint("Hold this speed and heading."); return; }
    if (!stw_settled(g_win, HOLD_S)) { hint("Speed is still settling. Keep holding."); return; }

    const StwLegPoint pt = stw_mean(g_win, HOLD_S);
    int i = same;
    if (!back) {
        // The average can be nearer a recorded speed than the last 3 s were
        if (stw_find(g_out, g_n, pt.raw) >= 0) return;
        i = g_n++;
        g_out[i] = pt;
    } else {
        g_back[i] = pt;
        g_have[i] = true;
    }
    Serial.printf("[STW] Leg %d: sensor %.2f kn, GPS %.2f kn %03.0f, heading %.0f\n", back ? 2 : 1, pt.raw / STW_KN,
                  hypotf(pt.vn, pt.ve) / STW_KN, stw_course(pt.vn, pt.ve), pt.hdg);
    clear_window();
    hint("Recorded %.1f %s.", convert_speed(pt.raw), u);
    if (!back && g_n == STW_CAL_MAX_POINTS) enter_back();
    else if (back && matched() == g_n) enter_review();
}

void stw_cal_loop() {
    if (g_state == STW_RUN_IDLE) return;
    const uint32_t now = millis();
    if ((int32_t)(now - g_next_ms) < 0) return;
    g_next_ms = now + 1000;
    extern uint32_t g_last_activity_ms;
    g_last_activity_ms = now;                   // the screen stays on for the helmsman
    if (g_state != STW_RUN_OUT && g_state != STW_RUN_BACK) return;
    // With demonstration data the boat sails the legs by itself
    if (nmea0183_settings().port == NMEA0183_PORT_DEMO)
        nmea_demo_speed_run(g_state == STW_RUN_OUT ? 1 : 2, g_state == STW_RUN_OUT ? g_n : matched());
    step(stw_cal_live());
}

void stw_run_start() { enter_out(); }
void stw_run_retry() { if (g_state != STW_RUN_IDLE) enter_out(); }
void stw_run_cancel() { enter(STW_RUN_IDLE, ""); g_hdg_from = -1; }
void stw_run_next() {
    if (g_state == STW_RUN_OUT && g_n >= MIN_SPEEDS) enter_back();
    else if (g_state == STW_RUN_BACK && matched() >= MIN_SPEEDS) enter_review();
}
void stw_run_save() {
    if (g_state != STW_RUN_REVIEW) return;
    if (const char* why = stw_cal_save_curve(g_fit.curve)) { hint("%s", why); return; }
    stw_run_cancel();
}

void stw_run_view(StwRunView* v) {
    memset(v, 0, sizeof(*v));
    v->state = g_state;
    v->title = g_title; v->text = g_text; v->hint = g_hint;
    v->hold_pct = g_hold * 100 / HOLD_S;
    v->n = g_n;
    v->matched = matched();
    v->can_next = (g_state == STW_RUN_OUT && g_n >= MIN_SPEEDS) || (g_state == STW_RUN_BACK && v->matched >= MIN_SPEEDS);
    memcpy(v->out, g_out, sizeof(g_out));
    memcpy(v->back, g_back, sizeof(g_back));
    memcpy(v->have, g_have, sizeof(g_have));
    v->quality = "";
    if (g_state == STW_RUN_REVIEW) {
        v->result = g_fit.curve;
        v->quality = g_fit.cur_spread < 0.2f * STW_KN ? "Good" : g_fit.cur_spread < 0.4f * STW_KN ? "Fair" : "Poor";
        v->cur_ms = hypotf(g_fit.cur_n, g_fit.cur_e);
        v->cur_deg = stw_course(g_fit.cur_n, g_fit.cur_e);
    }
}
