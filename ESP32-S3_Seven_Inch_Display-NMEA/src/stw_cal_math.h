// stw_cal_math.h — the arithmetic behind the water speed calibration
//
// Kept apart from the rest (stw_calibration.cpp) so it can be tested on a PC.
// All speeds are m/s.
//
// The curve: points of (sensor speed, actual speed), with straight lines
// between them. Below the first point it goes straight to zero, and above the
// last it keeps the last point's ratio. One point is a plain percentage.
//
// The automatic calibration: on two legs with opposite headings, GPS gives
//     G1 = V + C      G2 = -V + C
// where V is the boat's velocity through the water and C the current, so
//     V = (G1 - G2) / 2      C = (G1 + G2) / 2
// As these are vectors (speed and course), any steady current cancels, from
// the side as well as from ahead. If the two headings are known and aren't
// exactly opposite, |G1 - G2| = 2 V sin(angle between them / 2).

#ifndef STW_CAL_MATH_H
#define STW_CAL_MATH_H

#include <math.h>
#include <stdint.h>

#define STW_CAL_MAX_POINTS 10
static const float STW_KN = 0.514444f;            // m/s in a knot

struct StwPoint { float raw, real; };             // what the sensor says, what's true
struct StwCurve {
    uint8_t  n;                                   // points, in increasing order
    bool     on;                                  // use it
    StwPoint p[STW_CAL_MAX_POINTS];
};

// The actual speed for a sensor speed. Zero stays zero, so a moored boat never
// shows a speed. Going astern (negative) isn't corrected.
static inline float stw_curve_eval(const StwCurve& c, float raw) {
    if (c.n == 0 || !(raw > 0)) return raw;
    if (raw <= c.p[0].raw) return raw * c.p[0].real / c.p[0].raw;
    for (int i = 1; i < c.n; i++)
        if (raw <= c.p[i].raw) {
            const StwPoint &a = c.p[i - 1], &b = c.p[i];
            return a.real + (b.real - a.real) * (raw - a.raw) / (b.raw - a.raw);
        }
    const StwPoint& z = c.p[c.n - 1];
    return raw * z.real / z.raw;
}

// Into order of sensor speed: a list typed by hand can be in any order
static inline void stw_curve_sort(StwPoint* p, int n) {
    for (int i = 1; i < n; i++)
        for (int k = i; k > 0 && p[k].raw < p[k - 1].raw; k--) { const StwPoint t = p[k]; p[k] = p[k - 1]; p[k - 1] = t; }
}

// Nullptr if the points make a usable curve, else what's wrong with them
static inline const char* stw_curve_problem(const StwPoint* p, int n) {
    if (n < 0 || n > STW_CAL_MAX_POINTS) return "There can be at most 10 points.";
    for (int i = 0; i < n; i++) {
        if (!isfinite(p[i].raw) || !isfinite(p[i].real)) return "Every point needs two numbers.";
        if (p[i].raw < 0.1f * STW_KN || p[i].real < 0.1f * STW_KN) return "Speeds must be above 0.1 kn (zero is always zero).";
        if (p[i].raw > 100 * STW_KN || p[i].real > 100 * STW_KN) return "Speeds must be below 100 kn.";
        if (i && p[i].raw <= p[i - 1].raw) return "Two points have the same sensor speed.";
        if (i && p[i].real <= p[i - 1].real) return "Actual speed must go up as sensor speed goes up.";
    }
    return nullptr;
}

// ── Automatic calibration ────────────────────────────────────────────────
struct StwSample { float raw, vn, ve, hdg; };     // one second; hdg in degrees, NAN if not known
typedef StwSample StwLegPoint;                    // the average of a steady spell

static inline float stw_max(float a, float b) { return a > b ? a : b; }
static inline float stw_angle_diff(float a, float b) {        // a - b, -180..180
    float d = fmodf(a - b, 360.0f);
    return d > 180 ? d - 360 : d < -180 ? d + 360 : d;
}
static inline float stw_course(float vn, float ve) {          // 0-360
    float d = atan2f(ve, vn) * 57.2957795f;
    return d < 0 ? d + 360 : d;
}

static inline StwSample stw_mean(const StwSample* s, int n) {
    StwSample m = {0, 0, 0, NAN};
    float hn = 0, he = 0;
    for (int i = 0; i < n; i++) {
        m.raw += s[i].raw / n; m.vn += s[i].vn / n; m.ve += s[i].ve / n;
        hn += cosf(s[i].hdg / 57.2957795f); he += sinf(s[i].hdg / 57.2957795f);   // NAN if any is
    }
    if (isfinite(hn) && isfinite(he)) m.hdg = stw_course(hn, he);
    return m;
}

// How many of the latest seconds agree with the last three. s: oldest first.
static inline int stw_steady_for(const StwSample* s, int n) {
    if (n < 3) return n;
    const StwSample a = stw_mean(s + n - 3, 3);
    const float sog = hypotf(a.vn, a.ve), cog = stw_course(a.vn, a.ve);
    const float tr = stw_max(0.5f * STW_KN, 0.08f * a.raw), ts = stw_max(0.4f * STW_KN, 0.06f * sog);
    int m = 0;
    for (int i = n - 1; i >= 0; i--, m++) {
        if (fabsf(s[i].raw - a.raw) > tr || fabsf(hypotf(s[i].vn, s[i].ve) - sog) > ts) break;
        if (fabsf(stw_angle_diff(stw_course(s[i].vn, s[i].ve), cog)) > 15) break;
        if (isfinite(a.hdg) && isfinite(s[i].hdg) && fabsf(stw_angle_diff(s[i].hdg, a.hdg)) > 12) break;
    }
    return m;
}

// Not still speeding up or slowing down: the two halves agree. The sensor and
// the GPS lag by different amounts, so a point taken while accelerating is wrong.
static inline bool stw_settled(const StwSample* s, int n) {
    const StwSample a = stw_mean(s, n / 2), b = stw_mean(s + n - n / 2, n / 2);
    const float ga = hypotf(a.vn, a.ve), gb = hypotf(b.vn, b.ve);
    return fabsf(a.raw - b.raw) <= stw_max(0.2f * STW_KN, 0.025f * b.raw) &&
           fabsf(ga - gb) <= stw_max(0.2f * STW_KN, 0.025f * gb);
}

// Speeds this close count as the same one
static inline float stw_same_speed(float raw) { return stw_max(0.4f * STW_KN, 0.07f * raw); }

// The point of the leg closest to this sensor speed, if it's the same speed; -1 if none
static inline int stw_find(const StwLegPoint* p, int n, float raw) {
    int best = -1;
    for (int i = 0; i < n; i++)
        if (fabsf(p[i].raw - raw) <= stw_same_speed(p[i].raw) &&
            (best < 0 || fabsf(p[i].raw - raw) < fabsf(p[best].raw - raw))) best = i;
    return best;
}

struct StwFit {
    StwCurve curve;
    float cur_n, cur_e;        // average current
    float cur_spread;          // furthest any pair's current is from it
    const char* problem;       // nullptr if it worked
};

// out[i] and back[i] are the same speed on the two legs (have[i]: there is a back[i])
static inline StwFit stw_fit(const StwLegPoint* out, const StwLegPoint* back, const bool* have, int n) {
    StwFit f = {};
    StwPoint pt[STW_CAL_MAX_POINTS];
    float cn[STW_CAL_MAX_POINTS], ce[STW_CAL_MAX_POINTS];
    int m = 0;
    for (int i = 0; i < n && m < STW_CAL_MAX_POINTS; i++) {
        if (!have[i]) continue;
        const StwLegPoint &a = out[i], &b = back[i];
        float s = 1;                                          // sin(half the angle between the headings)
        if (isfinite(a.hdg) && isfinite(b.hdg)) s = fabsf(sinf(stw_angle_diff(a.hdg, b.hdg) / 2 / 57.2957795f));
        if (s < 0.7f) s = 1;                                  // more than 90 degrees out: the compass is wrong
        // The speeds on the two legs aren't quite the same: the middle of both
        pt[m] = {(a.raw + b.raw) / 2, hypotf(a.vn - b.vn, a.ve - b.ve) / 2 / s};
        cn[m] = (a.vn + b.vn) / 2; ce[m] = (a.ve + b.ve) / 2;
        f.cur_n += cn[m]; f.cur_e += ce[m];
        m++;
    }
    if (m == 0) { f.problem = "No speed was recorded in both directions."; return f; }
    f.cur_n /= m; f.cur_e /= m;
    for (int i = 0; i < m; i++) f.cur_spread = stw_max(f.cur_spread, hypotf(cn[i] - f.cur_n, ce[i] - f.cur_e));
    for (int i = 1; i < m; i++)                               // in order of sensor speed
        for (int j = i; j > 0 && pt[j].raw < pt[j - 1].raw; j--) { StwPoint t = pt[j]; pt[j] = pt[j - 1]; pt[j - 1] = t; }
    for (int i = 0; i < m; i++) {
        const float r = pt[i].real / pt[i].raw;
        if (r < 0.4f || r > 2.5f) {
            f.problem = "The sensor and the GPS disagree by more than 2.5 times. Check that the paddlewheel turns freely.";
            return f;
        }
    }
    // A curve has to keep going up: average neighbours that don't
    for (int i = 1; i < m; ) {
        if (pt[i].raw - pt[i - 1].raw > 0.05f * STW_KN && pt[i].real - pt[i - 1].real > 0.02f * STW_KN) { i++; continue; }
        pt[i - 1] = {(pt[i].raw + pt[i - 1].raw) / 2, (pt[i].real + pt[i - 1].real) / 2};
        for (int j = i; j < m - 1; j++) pt[j] = pt[j + 1];
        m--;
        if (i > 1) i--;
    }
    f.curve.n = (uint8_t)m;
    f.curve.on = true;
    for (int i = 0; i < m; i++) f.curve.p[i] = pt[i];
    return f;
}

#endif // STW_CAL_MATH_H
