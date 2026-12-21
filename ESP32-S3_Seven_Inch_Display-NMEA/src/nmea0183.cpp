// nmea0183.cpp — see nmea0183.h

#include "nmea0183.h"

#include <Preferences.h>
#include <HardwareSerial.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include "esp_heap_caps.h"
#include "nmea_demo.h"
#include "nmea0183_fields.h"   // reads the values out of each sentence

static const char* PREFS_NS = "nmea0183";

// RS485 terminal on the Waveshare ESP32-S3-Touch-LCD-7. Pin directions are
// from Waveshare's Arduino RS485 demo (UART RX = GPIO15, TX = GPIO16); their
// pin table names the nets from the transceiver side, which reads backwards.
// TX is configured even though nothing is sent: it idles HIGH, which keeps the
// auto-direction transceiver in receive mode. A floating TX could drive the bus.
static const int RS485_RX_PIN = 15;
static const int RS485_TX_PIN = 16;

// "Sensor AD" connector (J8: 3V3, GND, AD). Its AD pin goes straight to the
// ESP32-S3's GPIO6, with nothing in between: 3.3 V logic only. The UART driver
// turns the pin's pull-up on, so with nothing connected it reads as idle.
static const int SENSOR_RX_PIN = 6;

// UART driver receive buffer. 38400 baud is ~3.8 KB/s, so this covers about
// half a second of the reader task not running.
static const size_t N0183_UART_RX_BUF = 2048;

// Recent sentences kept for the web page's traffic window.
static const int N0183_LOG_LINES = 64;
// An NMEA sentence is at most 82 characters including "$" and CR/LF. Longer
// "lines" are noise (usually a wrong baud rate); they're cut at this length.
static const int N0183_LINE_MAX = 96;

enum : uint8_t {
    N0183_CK_NONE = 0,   // valid start, no checksum (allowed for some sentences)
    N0183_CK_OK   = 1,   // checksum matches
    N0183_CK_BAD  = 2,   // checksum present but wrong
    N0183_CK_JUNK = 3,   // not a sentence: wrong baud, swapped A/B, or noise
    N0183_CK_INFO = 4,   // a note from the display itself (port opened etc.)
    N0183_CK_SKIP = 5,   // good, but not used: the serial port sends this type too
};

struct LogEntry {
    uint32_t seq;
    uint8_t  kind;
    uint8_t  port;       // PORT_MAIN or PORT_SENSOR
    char     text[N0183_LINE_MAX];
};

static Nmea0183Settings settings;
static bool settings_loaded = false;

static LogEntry*         g_log = nullptr;      // ring of N0183_LOG_LINES, in PSRAM
static uint32_t          g_seq = 0;            // sequence number of the newest entry
static SemaphoreHandle_t g_log_mutex = nullptr;

// The two inputs: the serial port (or demonstration data), and the sensor port.
enum : uint8_t { PORT_MAIN = 0, PORT_SENSOR = 1, PORT_COUNT = 2 };

// Different sentence types kept per port ("GGA", "MWV"...), for the status line
static const int N0183_MAX_TYPES = 48;

// A sensor port sentence is only used if PORT_MAIN hasn't sent a good one of
// the same type for this long. Long enough to span a talker's slow sentences,
// and short enough for the sensor port to take over when that talker stops.
static const uint32_t N0183_TYPE_OWNED_MS = 10000;

// Each port has its own, including the line being received: the streams are
// only mixed as whole sentences. Written by one task at a time (the reader, or
// the demonstration for PORT_MAIN), read by the web page.
struct PortState {
    volatile uint32_t sentences, bad, junk, bytes;
    volatile uint32_t last_sentence_ms, last_junk_ms, last_byte_ms, opened_ms;
    char         types[N0183_MAX_TYPES][4];
    volatile uint32_t type_ms[N0183_MAX_TYPES];   // when each type last arrived
    volatile int type_count;
    bool   open;
    char   line[N0183_LINE_MAX];
    size_t len;
    bool   garbage;
};
static PortState ports[PORT_COUNT];

static TaskHandle_t  task_handle = nullptr;
static volatile bool task_run = false;

// ── Settings (own NVS namespace) ────────────────────────────────────────
bool nmea0183_valid_baud(uint32_t baud) {
    switch (baud) {
        case 4800: case 9600: case 19200: case 38400: case 57600: case 115200: return true;
        default: return false;
    }
}

const char* nmea0183_port_name(uint8_t port) {
    switch (port) {
        case NMEA0183_PORT_RS485: return "RS485 terminal";
        case NMEA0183_PORT_DEMO:  return "Demonstration";
        default:                  return "Off";
    }
}

void nmea0183_load(Nmea0183Settings& s) {
    s = Nmea0183Settings();
    Preferences p;
    if (p.begin(PREFS_NS, true)) {
        s.port = p.getUChar("port", NMEA0183_PORT_OFF);
        s.baud = p.getULong("baud", 4800);
        s.auto_reconnect = p.getBool("reconnect", true);
        s.sensor_on = p.getBool("sensor", false);
        s.sensor_baud = p.getULong("sensorbaud", 9600);
        p.end();
    }
    if (s.port > NMEA0183_PORT_DEMO) s.port = NMEA0183_PORT_OFF;
    if (!nmea0183_valid_baud(s.baud)) s.baud = 4800;
    if (!nmea0183_valid_baud(s.sensor_baud)) s.sensor_baud = 9600;
}

void nmea0183_save(const Nmea0183Settings& s) {
    Preferences p;
    if (!p.begin(PREFS_NS, false)) {
        Serial.println("[0183] ERROR: could not open settings");
        return;
    }
    p.putUChar("port", s.port);
    p.putULong("baud", s.baud);
    p.putBool("reconnect", s.auto_reconnect);
    p.putBool("sensor", s.sensor_on);
    p.putULong("sensorbaud", s.sensor_baud);
    p.end();
}

const Nmea0183Settings& nmea0183_settings() {
    if (!settings_loaded) {
        nmea0183_load(settings);
        settings_loaded = true;
    }
    return settings;
}

// ── Traffic log ─────────────────────────────────────────────────────────
static void log_add(uint8_t port, uint8_t kind, const char* text, size_t len) {
    if (!g_log || !g_log_mutex) return;
    if (len > N0183_LINE_MAX - 1) len = N0183_LINE_MAX - 1;
    xSemaphoreTake(g_log_mutex, portMAX_DELAY);
    uint32_t seq = g_seq + 1;
    LogEntry& e = g_log[seq % N0183_LOG_LINES];
    e.seq = seq;
    e.kind = kind;
    e.port = port;
    memcpy(e.text, text, len);
    e.text[len] = '\0';
    g_seq = seq;
    xSemaphoreGive(g_log_mutex);
}

static void log_info(uint8_t port, const char* fmt, ...) {
    char tmp[N0183_LINE_MAX];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    if (n < 0) return;
    log_add(port, N0183_CK_INFO, tmp, strlen(tmp));
    Serial.printf("[0183] %s%s\n", port == PORT_SENSOR ? "Sensor port: " : "", tmp);
}

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// The 3-letter type in a sentence's address field: "$GPGGA," -> talker "GP" +
// type "GGA". Proprietary sentences ("$PGRME,") have no talker, so it's their
// first 3 letters. Null if there isn't one.
static const char* sentence_type(const char* line, size_t len) {
    const char* comma = (const char*)memchr(line, ',', len);
    size_t alen = comma ? (size_t)(comma - line) - 1 : len - 1;
    if (alen < 3) return nullptr;
    return (line[1] == 'P') ? line + 2 : line + 1 + alen - 3;
}

static void note_type(PortState& ps, const char* t, uint32_t now) {
    for (int i = 0; i < ps.type_count; ++i)
        if (memcmp(ps.types[i], t, 3) == 0) { ps.type_ms[i] = now; return; }
    if (ps.type_count >= N0183_MAX_TYPES) return;
    memcpy(ps.types[ps.type_count], t, 3);
    ps.types[ps.type_count][3] = '\0';
    ps.type_ms[ps.type_count] = now;
    ps.type_count = ps.type_count + 1;   // last, as other tasks read the list
}

// Is the serial port (or the demonstration) sending this sentence type?
static bool main_port_sends(const char* t) {
    const PortState& mp = ports[PORT_MAIN];
    for (int i = 0; i < mp.type_count; ++i)
        if (memcmp(mp.types[i], t, 3) == 0) {
            const uint32_t seen = mp.type_ms[i];   // before the clock: another task may update it
            return millis() - seen < N0183_TYPE_OWNED_MS;
        }
    return false;
}

// Classify one received line, update the counters and log it.
static void finish_line(uint8_t port, const char* line, size_t len, bool had_garbage) {
    PortState& ps = ports[port];
    uint8_t kind;
    if (had_garbage || len < 6 || (line[0] != '$' && line[0] != '!')) {
        kind = N0183_CK_JUNK;
    } else {
        kind = N0183_CK_NONE;
        const char* star = (const char*)memchr(line, '*', len);
        if (star) {
            size_t after = len - (size_t)(star - line) - 1;   // characters after '*'
            int hi = after >= 1 ? hex_val(star[1]) : -1;
            int lo = after >= 2 ? hex_val(star[2]) : -1;
            if (hi >= 0 && lo >= 0) {
                uint8_t sum = 0;
                for (const char* p = line + 1; p < star; ++p) sum ^= (uint8_t)*p;
                kind = (sum == (uint8_t)((hi << 4) | lo)) ? N0183_CK_OK : N0183_CK_BAD;
            } else {
                kind = N0183_CK_BAD;   // "*" with no valid hex after it
            }
        }
    }

    uint32_t now = millis();
    if (kind == N0183_CK_JUNK) {
        ps.junk = ps.junk + 1;
        ps.last_junk_ms = now;
    } else {
        ps.sentences = ps.sentences + 1;
        if (kind == N0183_CK_BAD) ps.bad = ps.bad + 1;
        else {
            ps.last_sentence_ms = now;
            if (const char* t = sentence_type(line, len)) {
                note_type(ps, t, now);
                if (port == PORT_SENSOR && main_port_sends(t)) kind = N0183_CK_SKIP;
            }
        }
    }
    log_add(port, kind, line, len);
    // Values for the displays: from sentences with a good checksum, or none
    if (kind == N0183_CK_OK || kind == N0183_CK_NONE) n0183_parse_sentence(line, len);
}

// ── Reader task (core 0, like the NMEA 2000 tasks) ──────────────────────
// Auto-reconnect: NMEA talkers send at least once a second, so a port that has
// been silent for RECONNECT_SILENCE_MS is treated as dropped (talker rebooted,
// cable pulled, UART stuck after a line fault). The port is then closed and
// reopened, waiting longer after each attempt that brings nothing back:
// 5 s, 10 s, 20 s, 40 s, then every 60 s. The first byte that arrives resets
// the wait. Unreadable data (wrong baud, swapped A/B) still counts as data:
// reopening can't fix that, so the port is left alone.
// Only the RS485 port does this. The sensor port is a plain input pin with a
// short lead: a GPS plugged in later is heard without reopening anything.
static const uint32_t RECONNECT_SILENCE_MS = 10000;
static const uint32_t RECONNECT_FIRST_MS   = 5000;
static const uint32_t RECONNECT_MAX_MS     = 60000;

static volatile uint32_t rc_attempts = 0;      // reopen attempts since data stopped
static volatile uint32_t rc_next_ms = 0;       // when the next attempt is due
static bool demo_active = false;

static void uart_begin() {
    Serial1.setRxBufferSize(N0183_UART_RX_BUF);   // must come before begin()
    Serial1.begin(settings.baud, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
    ports[PORT_MAIN].open = true;
}

static void sensor_uart_begin() {
    Serial2.setRxBufferSize(N0183_UART_RX_BUF);
    // Always give the RX pin: UART2's default pins are GPIO19/20, the CAN port
    Serial2.begin(settings.sensor_baud, SERIAL_8N1, SENSOR_RX_PIN, -1);
    ports[PORT_SENSOR].open = true;
}

static void uarts_end() {
    if (ports[PORT_MAIN].open)   Serial1.end();
    if (ports[PORT_SENSOR].open) Serial2.end();
    ports[PORT_MAIN].open = ports[PORT_SENSOR].open = false;
}

// Split received bytes into lines, keeping an unfinished one for next time
static void take_bytes(uint8_t port, const uint8_t* buf, size_t n) {
    PortState& ps = ports[port];
    for (size_t i = 0; i < n; ++i) {
        char c = (char)buf[i];
        if (c == '\r' || c == '\n') {
            if (ps.len) finish_line(port, ps.line, ps.len, ps.garbage);
            ps.len = 0;
            ps.garbage = false;
            continue;
        }
        if (ps.len >= (size_t)N0183_LINE_MAX - 1) {   // too long to be a sentence
            finish_line(port, ps.line, ps.len, true);
            ps.len = 0;
            ps.garbage = false;
        }
        if ((uint8_t)c < 0x20 || (uint8_t)c > 0x7E) {
            ps.garbage = true;
            c = '?';
        }
        ps.line[ps.len++] = c;
    }
}

// Read what has arrived on one port, up to one buffer. False if nothing had.
static bool read_port(uint8_t port, HardwareSerial& uart) {
    uint8_t buf[128];
    int avail = uart.available();
    if (avail <= 0) return false;
    size_t n = uart.read(buf, avail < (int)sizeof(buf) ? (size_t)avail : sizeof(buf));
    ports[port].bytes = ports[port].bytes + n;
    ports[port].last_byte_ms = millis();
    take_bytes(port, buf, n);
    return true;
}

static void reader_task(void*) {
    PortState& mp = ports[PORT_MAIN];
    uint32_t wait_ms = RECONNECT_FIRST_MS;

    while (task_run) {
        uint32_t now = millis();
        bool busy = ports[PORT_SENSOR].open && read_port(PORT_SENSOR, Serial2);

        if (mp.open && read_port(PORT_MAIN, Serial1)) {
            busy = true;
            if (rc_attempts) {
                log_info(PORT_MAIN, "Data is back after %lu reconnect attempt%s", (unsigned long)rc_attempts, rc_attempts == 1 ? "" : "s");
                rc_attempts = 0;
                wait_ms = RECONNECT_FIRST_MS;
            }
        } else if (mp.open) {
            // Silent port: reopen it, with a growing wait between attempts
            uint32_t since = mp.last_byte_ms ? mp.last_byte_ms : mp.opened_ms;
            if (settings.auto_reconnect && now - since >= RECONNECT_SILENCE_MS &&
                (rc_attempts == 0 || (int32_t)(now - rc_next_ms) >= 0)) {
                Serial1.end();
                uart_begin();
                mp.len = 0;
                mp.garbage = false;
                rc_attempts = rc_attempts + 1;
                rc_next_ms = now + wait_ms;
                log_info(PORT_MAIN, "No data for %lu s: reopened the port (attempt %lu, next in %lu s)",
                         (unsigned long)((now - since) / 1000), (unsigned long)rc_attempts,
                         (unsigned long)(wait_ms / 1000));
                wait_ms = wait_ms * 2 > RECONNECT_MAX_MS ? RECONNECT_MAX_MS : wait_ms * 2;
            }
        }
        // Always yield, so core 0 stays responsive
        vTaskDelay(pdMS_TO_TICKS(busy ? 1 : 10));
    }

    task_handle = nullptr;
    vTaskDelete(nullptr);
}

// Demonstration: sentences arrive whole from nmea_demo, on its task.
static void demo_line(const char* sentence, size_t len) {
    PortState& ps = ports[PORT_MAIN];
    ps.bytes = ps.bytes + len + 2;          // + CR/LF, as on a real port
    ps.last_byte_ms = millis();
    finish_line(PORT_MAIN, sentence, len, false);
}

static void stop_reader() {
    if (demo_active) {
        nmea_demo_stop_0183();
        demo_active = false;
        log_info(PORT_MAIN, "Demonstration data stopped");
    }
    if (task_handle) {
        task_run = false;
        uint32_t t0 = millis();
        while (task_handle && millis() - t0 < 500) vTaskDelay(pdMS_TO_TICKS(10));
    }
    for (uint8_t p = 0; p < PORT_COUNT; ++p)
        if (ports[p].open) log_info(p, "Port closed");
    uarts_end();
}

static void start_reader() {
    memset(ports, 0, sizeof(ports));
    rc_attempts = 0;
    ports[PORT_MAIN].opened_ms = ports[PORT_SENSOR].opened_ms = millis();

    if (settings.port == NMEA0183_PORT_DEMO) {
        log_info(PORT_MAIN, "Demonstration data: %d sentence types", nmea_demo_sentence_count());
        demo_active = true;
        nmea_demo_start_0183(demo_line);
    } else if (settings.port == NMEA0183_PORT_RS485) {
        uart_begin();
        log_info(PORT_MAIN, "Listening on %s at %lu baud%s", nmea0183_port_name(settings.port),
                 (unsigned long)settings.baud, settings.auto_reconnect ? ", reconnecting automatically" : "");
    }
    if (settings.sensor_on) {
        sensor_uart_begin();
        log_info(PORT_SENSOR, "Listening on GPIO%d at %lu baud", SENSOR_RX_PIN, (unsigned long)settings.sensor_baud);
    }
    if (!ports[PORT_MAIN].open && !ports[PORT_SENSOR].open) return;   // nothing to read

    task_run = true;
    if (xTaskCreatePinnedToCore(reader_task, "NMEA0183", 6144, nullptr, 2, &task_handle, 0) != pdPASS) {
        task_run = false;
        task_handle = nullptr;
        uarts_end();
        log_info(PORT_MAIN, "Couldn't start the reader (out of memory)");
    }
}

void nmea0183_begin() {
    if (!g_log_mutex) g_log_mutex = xSemaphoreCreateMutex();
    if (!g_log) {
        size_t bytes = sizeof(LogEntry) * N0183_LOG_LINES;
        g_log = (LogEntry*)heap_caps_calloc(1, bytes, MALLOC_CAP_SPIRAM);
        if (!g_log) g_log = (LogEntry*)calloc(1, bytes);
    }
    nmea0183_settings();   // load
    start_reader();
}

void nmea0183_apply(const Nmea0183Settings& s) {
    nmea0183_save(s);
    stop_reader();
    settings = s;
    settings_loaded = true;
    start_reader();
}

// ── Status and traffic for the web page ─────────────────────────────────
static String port_status(uint8_t port, const String& where, const char* junk_hint) {
    const PortState& ps = ports[port];
    if (!ps.open || !task_handle) return "Port not open";

    // Read before the clock: the reader task may update them at any moment
    const uint32_t ok_ms = ps.last_sentence_ms, junk_ms = ps.last_junk_ms, byte_ms = ps.last_byte_ms;
    const uint32_t now = millis();
    if (ok_ms && now - ok_ms < 5000)
        return "Receiving on " + where + ": " + String(ps.type_count) + " sentence type" + (ps.type_count == 1 ? "" : "s") +
               ", " + String(ps.sentences) + " sentences received";
    if (junk_ms && now - junk_ms < 5000)
        return "Receiving data on " + where + " that isn't NMEA 0183: " + junk_hint;
    if (port == PORT_MAIN && rc_attempts) {
        int32_t next = (int32_t)(rc_next_ms - now);
        return "No data on " + where + ": reconnecting (attempt " + String(rc_attempts) +
               (next > 0 ? ", next in " + String((next + 999) / 1000) + " s)" : ")");
    }
    if (ps.bytes == 0) return "Listening on " + where + ", no data yet";
    return "No data on " + where + " for " + String((now - byte_ms) / 1000) + " s";
}

String nmea0183_status() {
    if (settings.port == NMEA0183_PORT_OFF) return "Off";

    if (settings.port == NMEA0183_PORT_DEMO) {
        if (!nmea_demo_0183_running()) return "Demonstration data not running";
        return "Demonstration data: " + String(nmea_demo_sentence_count()) + " sentence types, " +
               String(ports[PORT_MAIN].sentences) + " sentences generated";
    }

    String where = String(nmea0183_port_name(settings.port)) + " at " + String(settings.baud) + " baud";
    return port_status(PORT_MAIN, where, "check the baud rate, or swap the A and B wires");
}

String nmea0183_sensor_status() {
    if (!settings.sensor_on) return "Off";
    String s = port_status(PORT_SENSOR, "sensor port at " + String(settings.sensor_baud) + " baud",
                           "check the baud rate, and that the output is 3.3 V TTL serial, not RS232");
    String skipped;
    const PortState& ps = ports[PORT_SENSOR];
    for (int i = 0; i < ps.type_count; ++i)
        if (main_port_sends(ps.types[i])) {
            if (skipped.length()) skipped += ", ";
            skipped += ps.types[i];
        }
    if (skipped.length() && s.startsWith("Receiving on"))
        s += ". Not used, as the serial port sends them: " + skipped;
    return s;
}

String nmea0183_log_json(uint32_t since) {
    String j;
    j.reserve(512);
    j += "{\"st\":\"";
    auto add_escaped = [&j](const String& st) {
        for (size_t i = 0; i < st.length(); ++i) {
            char c = st[i];
            if (c == '"' || c == '\\') j += '\\';
            j += c;
        }
    };
    add_escaped(nmea0183_status());
    j += "\",\"sensor\":\"";
    add_escaped(nmea0183_sensor_status());
    const PortState &a = ports[PORT_MAIN], &b = ports[PORT_SENSOR];   // counters cover both
    j += "\",\"n\":";   j += String(a.sentences + b.sentences);
    j += ",\"bad\":";   j += String(a.bad + b.bad);
    j += ",\"junk\":";  j += String(a.junk + b.junk);
    j += ",\"bytes\":"; j += String(a.bytes + b.bytes);

    if (!g_log || !g_log_mutex) {
        j += ",\"seq\":0,\"l\":[]}";
        return j;
    }

    xSemaphoreTake(g_log_mutex, portMAX_DELAY);
    uint32_t newest = g_seq;
    if (since > newest) since = 0;                          // display restarted
    uint32_t oldest = newest > (uint32_t)N0183_LOG_LINES ? newest - N0183_LOG_LINES + 1 : 1;
    uint32_t from = since + 1 > oldest ? since + 1 : oldest;
    j += ",\"seq\":";
    j += String(newest);
    j += ",\"l\":[";
    bool first = true;
    for (uint32_t s = from; s <= newest && newest > 0; ++s) {
        const LogEntry& e = g_log[s % N0183_LOG_LINES];
        if (!first) j += ',';
        first = false;
        j += '[';
        j += String(e.kind);
        j += ",\"";
        for (const char* p = e.text; *p; ++p) {   // printable ASCII only (see reader)
            if (*p == '"' || *p == '\\') j += '\\';
            j += *p;
        }
        j += e.port == PORT_SENSOR ? "\",1]" : "\",0]";
    }
    xSemaphoreGive(g_log_mutex);
    j += "]}";
    return j;
}
