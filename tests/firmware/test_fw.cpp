// Host test for OPS_Particle.cpp (speed survey, payload v2): vehicle detection,
// survey statistics, publish failure handling, battery-driven power modes,
// millis() wraparound, fuel-gauge faults, radar input robustness, event size
// limits, and remote updates (the OTA wait, the update restart, the watchdog,
// crash-loop recovery, the status event, the "awake" function). How to run it:
// tests/firmware/README.md.
//
// The firmware is compiled into this file, so every test runs in its own forked
// process with fresh globals. "name@ms" runs a test with millis() starting that
// many ms before it wraps.
#include "Particle.h"
#include "Solar2S.h"

unsigned long g_ms = 0;
unsigned long g_clockStart = 0;
bool g_timeValid = true;
time_t g_unixBase = 1764400000;
int g_pin[32] = {0};
bool g_verbose = false;
FakeLog Log;
FakeUsb Serial;
FakeUart Serial1;
FakeTime Time;
std::vector<Published> g_published;
std::vector<Published> g_failedPublishes;
std::vector<Published> g_oversize;
bool g_connected = true;
int g_failPublishAt = -1;
int g_publishAttempts = 0;
int g_maxEvent = 1024;
FakeParticle Particle;
FakeCellular Cellular;
int g_sleeps = 0;
std::vector<bool> g_sleepKeptNetwork;
int g_lipoState = BATTERY_STATE_DISCHARGING;
float g_lipoV = 3.95f;
int g_radarPinWhenSleeping = -1;
unsigned long g_lastSleepAt = 0;
void (*g_onWake)() = nullptr;
FakeSystem System;
FakeRGB RGB;
TwoWire Wire;
FakeGauge g_gauge;
float g_soc = 80;
float g_packV = 7.92f;
float g_socOnWake = -2;
std::vector<RestartRecord> g_restarts;
void (*g_restartHook)(int, uint32_t) = nullptr;
unsigned long g_publishBlockMs = 0;
std::vector<Published> g_otherEvents;
std::vector<Published> g_otherFailed;
int g_failOtherPublishes = 0;
std::map<std::string, CloudFunction> g_functions;
bool g_connectCalled = false;
int g_connectCalls = 0;
bool g_functionAfterConnect = false;
unsigned long g_sleepOverheadMs = 0;
int g_resetReason = RESET_REASON_POWER_DOWN;
uint32_t g_resetReasonData = 0;
bool g_featureResetInfo = false;
bool g_updatesEnabled = true;
bool g_updatesPending = false;
bool g_updatesForced = false;
int g_disableUpdatesOffline = 0;
std::vector<std::pair<unsigned long, bool>> g_updateFlagChanges;
bool g_resetEnabled = true;
bool g_resetPending = false;
bool g_otaRunning = false;
void (*g_sysHandler)(system_event_t, int) = nullptr;
int g_sysHandlerEvents = 0;
FakeWatchdog Watchdog;

#ifndef FW_SOURCE
#define FW_SOURCE "../../OPS_Particle/src/OPS_Particle.cpp"
#endif
#include FW_SOURCE

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <map>
#include <random>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

static int failures = 0;
// The firmware's MAX_READING_MPH. A copy, so the suite also builds against older firmware.
static const float MAX_MPH = 500.0f;
#define CHECK(cond) do { if (!(cond)) { printf("  FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)

// ---- clock -------------------------------------------------------------------
// Everything is relative to g_clockStart, so a test behaves the same whatever
// value millis() starts at, including just below the wrap.
static void startClockBeforeWrap(unsigned long ms) { g_ms = g_clockStart = 0UL - ms; }
static time_t unixAt(unsigned long ms) { return g_unixBase + (time_t)((ms - g_clockStart) / 1000); }

// ---- radar line scheduler (only delivered while the radar is powered) --------
static std::multimap<unsigned long, std::string> sched;   // key: ms after g_clockStart
static void atRaw(unsigned long ms, const std::string &bytes) { sched.insert({ms - g_clockStart, bytes}); }
static void at(unsigned long ms, const std::string &line) { atRaw(ms, line + "\r\n"); }
static void car(unsigned long startMs, int reads, float firstSpeed, float step, unsigned long spacing = 150) {
    for (int i = 0; i < reads; i++) {
        char b[32]; snprintf(b, sizeof b, "%.1f", firstSpeed + step * i);
        at(startMs + i * spacing, b);
    }
}
// Other scheduled actions (OTA events, link changes), run at their time.
static std::multimap<unsigned long, std::function<void()>> actions;
static void atDo(unsigned long ms, std::function<void()> fn) { actions.insert({ms - g_clockStart, fn}); }
static void tick() {
    g_ms += 10;
    while (!sched.empty() && sched.begin()->first <= g_ms - g_clockStart) {
        if (g_pin[D2] == HIGH) Serial1.feed(sched.begin()->second);
        sched.erase(sched.begin());
    }
    while (!actions.empty() && actions.begin()->first <= g_ms - g_clockStart) {
        auto fn = actions.begin()->second;
        actions.erase(actions.begin());
        fn();
    }
    System.process();
    loop();
}
static bool runUntil(const std::function<bool()> &cond, unsigned long maxMs) {
    unsigned long start = g_ms;
    while (g_ms - start < maxMs) { tick(); if (cond()) return true; }
    return false;
}
static void runFor(unsigned long ms) { runUntil([] { return false; }, ms); }
// Run until millis() reaches t (t must be less than 2^63 ms ahead).
static void runTo(unsigned long t) { while ((long)(t - g_ms) > 0) tick(); }
static bool waitPublishes(size_t n, unsigned long maxMs) { return runUntil([n] { return g_published.size() >= n; }, maxMs); }
// Start a fresh batch and window at millis() == ms (ms must not be in the past).
static void restartWindowAt(unsigned long ms) { g_ms = ms; resetBatch(); startWindow(); }

// ---- tiny parser for the flat payload ----------------------------------------
static long num(const std::string &j, const char *key) {
    std::string k = std::string("\"") + key + "\":";
    size_t p = j.find(k);
    if (p == std::string::npos) { printf("  missing key %s\n", key); failures++; return -999999; }
    return strtol(j.c_str() + p + k.size(), nullptr, 10);
}
static std::vector<long> arr(const std::string &j, const char *key) {
    std::vector<long> v;
    std::string k = std::string("\"") + key + "\":[";
    size_t p = j.find(k);
    if (p == std::string::npos) { printf("  missing array %s\n", key); failures++; return v; }
    const char *s = j.c_str() + p + k.size();
    while (*s && *s != ']') { char *e; v.push_back(strtol(s, &e, 10)); s = (*e == ',') ? e + 1 : e; }
    return v;
}
static void show(const Published &p) { printf("  %s (%zu B): %s\n", p.name.c_str(), p.data.size(), p.data.c_str()); }
// The {...} object for one direction ("in" or "out").
static std::string sect(const std::string &j, const char *dir) {
    std::string k = std::string("\"") + dir + "\":{";
    size_t p = j.find(k);
    if (p == std::string::npos) { printf("  missing section %s\n", dir); failures++; return ""; }
    size_t e = j.find('}', p);
    return j.substr(p + k.size() - 1, e - (p + k.size() - 1) + 1);
}
// "veh":[[o,s],...] -> {{o,s},...}; empty if absent
static std::vector<std::pair<long, long>> veh(const std::string &j) {
    std::vector<std::pair<long, long>> v;
    size_t p = j.find("\"veh\":[");
    if (p == std::string::npos) return v;
    const char *s = j.c_str() + p + 7;
    while (*s == '[' || *s == ',') {
        if (*s == ',') { s++; continue; }
        char *e; long o = strtol(s + 1, &e, 10); long sp = strtol(e + 1, &e, 10);
        v.push_back({o, sp}); s = e + 1;           // skip ']'
    }
    return v;
}
static bool has(const std::string &j, const char *key) { return j.find(std::string("\"") + key + "\":") != std::string::npos; }
static const std::string &last() { return g_published.back().data; }

// ---- strict JSON check (RFC 8259 grammar, no extensions) ---------------------
struct JsonCheck {
    const char *p;
    void ws() { while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++; }
    static bool digit(char c) { return c >= '0' && c <= '9'; }
    bool value(int depth) {
        if (depth > 64) return false;
        ws();
        switch (*p) {
        case '{': return object(depth);
        case '[': return array(depth);
        case '"': return str();
        case 't': return lit("true");
        case 'f': return lit("false");
        case 'n': return lit("null");
        default: return number();
        }
    }
    bool lit(const char *w) { size_t n = strlen(w); if (strncmp(p, w, n) != 0) return false; p += n; return true; }
    bool object(int depth) {
        p++; ws();
        if (*p == '}') { p++; return true; }
        for (;;) {
            ws();
            if (!str()) return false;
            ws();
            if (*p++ != ':') return false;
            if (!value(depth + 1)) return false;
            ws();
            if (*p == ',') { p++; continue; }
            if (*p == '}') { p++; return true; }
            return false;
        }
    }
    bool array(int depth) {
        p++; ws();
        if (*p == ']') { p++; return true; }
        for (;;) {
            if (!value(depth + 1)) return false;
            ws();
            if (*p == ',') { p++; continue; }
            if (*p == ']') { p++; return true; }
            return false;
        }
    }
    bool str() {
        if (*p != '"') return false;
        p++;
        while (*p && *p != '"') {
            if ((unsigned char)*p < 0x20) return false;
            if (*p == '\\') {
                p++;
                if (*p == 'u') { for (int i = 0; i < 4; i++) { p++; if (!isxdigit((unsigned char)*p)) return false; } }
                else if (!*p || !strchr("\"\\/bfnrt", *p)) return false;
            }
            p++;
        }
        if (*p != '"') return false;
        p++;
        return true;
    }
    bool number() {
        if (*p == '-') p++;
        if (*p == '0') p++;
        else if (digit(*p)) { while (digit(*p)) p++; }
        else return false;
        if (*p == '.') { p++; if (!digit(*p)) return false; while (digit(*p)) p++; }
        if (*p == 'e' || *p == 'E') { p++; if (*p == '+' || *p == '-') p++; if (!digit(*p)) return false; while (digit(*p)) p++; }
        return true;
    }
};
static bool validJson(const std::string &s) {
    if (strlen(s.c_str()) != s.size()) return false;    // no NUL inside
    JsonCheck j{s.c_str()};
    if (!j.value(0)) return false;
    j.ws();
    return *j.p == '\0';
}
// A vehicle list, if present, must list every counted vehicle.
static bool vehicleListCompleteOrAbsent(const std::string &j) {
    if (!has(j, "veh")) return true;
    return (long)veh(j).size() == num(sect(j, "in"), "n") + num(sect(j, "out"), "n");
}

// Checked after every test: every event the firmware tried to publish was
// valid JSON, within the limit, and had a complete vehicle list or none.
static void checkAllPublishes() {
    std::vector<const Published *> all;
    for (const auto &p : g_published) all.push_back(&p);
    for (const auto &p : g_failedPublishes) all.push_back(&p);
    for (const Published *p : all) {
        if (!validJson(p->data)) { printf("  FAIL: not valid JSON: %s\n", p->data.c_str()); failures++; }
        if (!vehicleListCompleteOrAbsent(p->data)) { printf("  FAIL: incomplete vehicle list: %s\n", p->data.c_str()); failures++; }
    }
    for (const auto &p : g_oversize) { printf("  FAIL: %zu B event over the limit: %s\n", p.data.size(), p.data.c_str()); failures++; }
    for (const auto *list : {&g_otherEvents, &g_otherFailed}) {
        for (const auto &p : *list) {
            if (!validJson(p.data)) { printf("  FAIL: %s not valid JSON: %s\n", p.name.c_str(), p.data.c_str()); failures++; }
            if (p.data.size() > 100) { printf("  FAIL: %s is %zu B, more than the documented 100\n", p.name.c_str(), p.data.size()); failures++; }
        }
    }
}

// ============================================================================
// Existing behaviour
// ============================================================================
static void t_normal() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    CHECK(state == STATE_COLLECT);
    CHECK(powerMode == MODE_NORMAL);
    car(w0 + 10000, 14, 30.0f, 0.32f);            // in, peak 34.16
    car(w0 + 20000, 9, -26.0f, -0.27f);           // out, peak 28.16
    at(w0 + 30000, "{\"Speed\":12}");              // JSON line: ignored
    at(w0 + 30500, "0.2");                         // below 0.5 mph: ignored
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    const std::string &j = g_published[0].data;
    CHECK(g_published[0].name == "speed_survey");
    CHECK(num(j, "v") == 2);
    CHECK(num(j, "w") == 300);
    CHECK(num(j, "m") == 0);
    CHECK(num(j, "b") == 80);
    CHECK(num(j, "mv") == 7920);
    CHECK(num(j, "q") == 0);
    CHECK(num(j, "t") == (long)unixAt(w0));
    std::string in = sect(j, "in"), out = sect(j, "out");
    CHECK(num(in, "n") == 1 && num(in, "p50") == 34 && num(in, "p85") == 34 && num(in, "max") == 34);
    CHECK((arr(in, "h") == std::vector<long>{0, 0, 0, 0, 0, 0, 1}));      // 30-34 bin
    CHECK(num(out, "n") == 1 && num(out, "max") == 28);
    CHECK((arr(out, "h") == std::vector<long>{0, 0, 0, 0, 0, 1}));        // 25-29 bin
    CHECK((veh(j) == std::vector<std::pair<long, long>>{{10, 34}, {20, -28}}));
    CHECK(g_sleeps == 0);
    // next window: no traffic -> an empty survey, counts reset
    CHECK(waitPublishes(2, 320000));
    show(g_published[1]);
    CHECK(num(sect(last(), "in"), "n") == 0 && num(sect(last(), "out"), "n") == 0);
    CHECK(!has(last(), "p50") && !has(last(), "h"));
    CHECK(has(last(), "veh") && veh(last()).empty());      // "veh":[] = complete, no vehicles
    CHECK(g_pin[D2] == HIGH);
}

static void t_survey() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    // 100 inbound cars, speeds 20..39 mph five times each, 3 readings each
    for (int i = 0; i < 100; i++) car(w0 + 1000 + i * 2000, 3, 20.0f + (i % 20), 0.0f);
    // noise: 5 single-reading blips and 3 slow walkers
    for (int i = 0; i < 5; i++) at(w0 + 210000 + i * 3000, "33.0");
    for (int i = 0; i < 3; i++) car(w0 + 230000 + i * 3000, 4, 3.0f, 0.0f);
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    std::string in = sect(last(), "in");
    CHECK(num(in, "n") == 100);
    CHECK(num(in, "p50") == 29);       // 50th of 100 sorted values (20,20,20,20,20,21,...)
    CHECK(num(in, "p85") == 36);       // 85th
    CHECK(num(in, "max") == 39);
    CHECK((arr(in, "h") == std::vector<long>{0, 0, 0, 0, 25, 25, 25, 25}));
    CHECK(num(last(), "q") == 8);
    CHECK(num(sect(last(), "out"), "n") == 0);
    CHECK(!has(last(), "veh"));                    // 100 > MAX_VEHICLE_LIST
}

static void t_heavy() {
    // Kelly Drive rush hour and worse: ~280 cars per window, both directions,
    // speeds 5..125 mph so every histogram bin is used. Must stay one event.
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    int sent = 0;
    for (unsigned long t = 500; t < 295000; t += 1070, sent++) {
        float v = 5.0f + (sent * 7) % 121;
        car(w0 + t, 2, (sent % 2) ? -v : v, 0.0f, 60);
    }
    CHECK(waitPublishes(1, 320000));
    runUntil([] { return state == STATE_COLLECT; }, 5000);
    show(g_published[0]);
    CHECK(g_published.size() == 1);
    long total = num(sect(last(), "in"), "n") + num(sect(last(), "out"), "n");
    printf("  %d cars sent, %ld counted, payload %zu bytes\n", sent, total, last().size());
    CHECK(total == sent);
    CHECK(last().size() < 782);
    CHECK(arr(sect(last(), "in"), "h").size() == HIST_BINS);
    CHECK(num(sect(last(), "in"), "max") > 120);
    CHECK(!has(last(), "veh"));
}

static void t_small_limit() {
    // If the event limit were tiny, histograms are dropped instead of truncating.
    g_soc = 80; g_maxEvent = 170;
    setup();
    unsigned long w0 = g_ms;
    for (int i = 0; i < 20; i++) car(w0 + 1000 + i * 2000, 3, 10.0f + i * 3, 0.0f);
    for (int i = 0; i < 20; i++) car(w0 + 60000 + i * 2000, 3, -(10.0f + i * 3), 0.0f);
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    CHECK(last().size() <= 170);
    CHECK(!has(last(), "h") && !has(last(), "veh"));
    CHECK(num(sect(last(), "in"), "n") == 20);
}

static void t_publish_fail() {
    g_soc = 80; g_failPublishAt = 0;               // first window's publish fails
    setup();
    unsigned long w0 = g_ms;
    car(w0 + 5000, 3, 30.0f, 0.0f);
    CHECK(runUntil([] { return g_publishAttempts >= 1; }, 320000));
    runUntil([] { return state == STATE_COLLECT; }, 5000);
    CHECK(g_published.empty());
    car(g_ms + 5000, 3, 40.0f, 0.0f);
    CHECK(waitPublishes(1, 320000));              // second window carries both
    show(g_published[0]);
    CHECK(num(last(), "w") == 600);
    CHECK(num(sect(last(), "in"), "n") == 2 && num(sect(last(), "in"), "max") == 40);
    { auto v = veh(last()); CHECK(v.size() == 2 && v[0] == std::make_pair(5L, 30L) && v[1].first > 300 && v[1].second == 40); }
    CHECK(num(last(), "t") == (long)unixAt(w0));
    CHECK(g_failedPublishes.size() == 1 && num(g_failedPublishes[0].data, "t") == num(last(), "t"));
    CHECK(g_failedPublishes.size() == 1 && num(g_failedPublishes[0].data, "w") == 300);
}

// Offline boot: the clock is set partway through the first window, the first
// publish fails, and the merged republish must carry exactly the same "t", so
// a consumer can tell it replaces the first event.
static void t_same_t() {
    g_soc = 80; g_timeValid = false; g_failPublishAt = 0;
    g_ms += 437;             // millis() and the clock's seconds don't tick over together
    setup();
    unsigned long w0 = g_ms;
    car(w0 + 5000, 3, 30.0f, 0.0f);                // closed while the clock isn't set yet
    runFor(100000);
    g_timeValid = true;
    car(g_ms + 5000, 3, 35.0f, 0.0f);
    CHECK(runUntil([] { return g_publishAttempts >= 1; }, 320000));
    CHECK(g_published.empty() && g_failedPublishes.size() == 1);
    // Try every phase of the second publish within a second, so a "t" that was
    // worked out again from Time.now() and millis() would come out 1 s off.
    for (int phase = 0; phase < 100; phase++) {
        runUntil([] { return state == STATE_COLLECT; }, 5000);
        g_ms += 10;
        if (phase == 0) car(g_ms + 5000, 3, 40.0f, 0.0f);
        char b[1024];
        formatSurvey(b, sizeof b, true, true);
        CHECK(num(b, "t") == num(g_failedPublishes[0].data, "t"));
    }
    CHECK(waitPublishes(1, 320000));
    show(g_failedPublishes[0]);
    show(g_published[0]);
    long t1 = num(g_failedPublishes[0].data, "t"), t2 = num(last(), "t");
    CHECK(t1 != 0);
    CHECK(t1 == t2);
    CHECK(labs(t1 - (long)unixAt(w0)) <= 1);
    CHECK(num(g_failedPublishes[0].data, "w") == 300 && num(last(), "w") == 600);
    CHECK(num(sect(last(), "in"), "n") == 3);
    auto v = veh(last());
    CHECK(v.size() == 3 && labs(v[0].first - 5) <= 1 && v[2].first > 300);
}

// Offline for more than 18.2 h (65535 s) in normal mode on a quiet road: the
// vehicle list must carry the true offsets, not offsets stuck at 65535. The
// hourly modem restart (a 30 s sleep and the radar warm-up) doesn't lose the
// batch; the cars are timed to miss those gaps, which drift by about 33 s an hour.
static void t_long_offline() {
    g_soc = 80; g_connected = false;
    setup();
    unsigned long w0 = g_ms;
    const int hours = 20;
    for (int h = 0; h < hours; h++) car(w0 + h * 3600000UL + 1205000, 3, 30.0f, 0.0f);
    runFor(hours * 3600000UL);
    CHECK(g_published.empty() && g_restarts.empty());
    CHECK(g_sleeps == hours - 1);
    g_connected = true;
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    auto v = veh(last());
    CHECK((int)v.size() == hours);
    for (int h = 0; h < hours && h < (int)v.size(); h++) {
        CHECK(labs(v[h].first - (h * 3600L + 1205)) <= 1 && v[h].second == 30);
    }
    CHECK(!v.empty() && v.back().first > 65535);
    CHECK(num(last(), "t") == (long)unixAt(w0));
    CHECK(num(last(), "w") >= hours * 3600L - g_sleeps * 33L);
}

static void t_offline_then_online() {
    g_soc = 80; g_connected = false;
    setup();
    unsigned long w0 = g_ms;
    car(w0 + 5000, 5, 25.0f, 0.0f);
    runFor(310000);                                // window ends while offline
    CHECK(g_published.empty());
    g_connected = true;
    car(g_ms + 5000, 5, 31.0f, 0.0f);
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    CHECK(num(sect(last(), "in"), "n") == 2);
    CHECK(num(last(), "w") == 600);
    CHECK(num(last(), "t") == (long)unixAt(w0));
}

static void t_low_mode() {
    g_soc = 45;
    setup();
    CHECK(powerMode == MODE_LOW);
    CHECK(state == STATE_WAIT_CONNECTED);
    CHECK(g_pin[D2] == LOW);                       // radar off while connecting
    tick();
    CHECK(state == STATE_RADAR_WARMUP);
    CHECK(g_pin[D2] == HIGH);
    unsigned long warm = g_ms;
    runUntil([] { return state == STATE_COLLECT; }, 5000);
    CHECK(g_ms - warm >= RADAR_BOOT_MS);
    car(g_ms + 20000, 6, 22.0f, 0.5f);
    CHECK(waitPublishes(1, 70000));
    show(g_published[0]);
    CHECK(num(last(), "w") == 60);
    CHECK(num(last(), "m") == 1);
    CHECK(num(sect(last(), "in"), "n") == 1);
    runUntil([] { return g_sleeps >= 1; }, 5000);
    CHECK(g_sleeps == 1);
    CHECK(g_radarPinWhenSleeping == LOW);

    g_soc = 52;                                    // above 50 but below 55: stay low
    CHECK(waitPublishes(2, 80000));
    CHECK(num(last(), "m") == 1 && num(last(), "w") == 60);
    runUntil([] { return g_sleeps >= 2; }, 5000);
    CHECK(g_sleeps == 2);

    g_soc = 56;                                    // charged during the window
    CHECK(waitPublishes(3, 80000));
    runUntil([] { return state == STATE_COLLECT; }, 5000);
    CHECK(powerMode == MODE_NORMAL);
    CHECK(g_sleeps == 2);
    CHECK(waitPublishes(4, 320000));
    CHECK(num(last(), "m") == 0 && num(last(), "w") == 300);

    g_soc = 49; g_socOnWake = 60;
    CHECK(waitPublishes(5, 320000));
    runUntil([] { return g_sleeps >= 3; }, 5000);
    CHECK(g_sleeps == 3);
    CHECK(g_radarPinWhenSleeping == LOW);
    CHECK(powerMode == MODE_NORMAL);               // read at wake
    CHECK(waitPublishes(6, 330000));
    CHECK(num(last(), "m") == 0 && num(last(), "b") == 60);
}

// The Boron's own LiPo voltage is sent as "lv" (mV), -1 when there is no LiPo or
// the read fails.
static void t_lipo() {
    g_soc = 80; g_lipoV = 3.912f;
    setup();
    car(g_ms + 20000, 4, 30.0f, 0.0f);
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    CHECK(num(last(), "lv") == 3912);
    CHECK(num(last(), "mv") == 7920);              // the Solar 2S pack is still reported
    g_lipoState = BATTERY_STATE_DISCONNECTED;
    CHECK(waitPublishes(2, 320000));
    CHECK(num(last(), "lv") == -1);
    g_lipoState = BATTERY_STATE_CHARGING; g_lipoV = -1.0f;    // gauge I2C error
    CHECK(waitPublishes(3, 320000));
    CHECK(num(last(), "lv") == -1);
    g_lipoV = 7.5f;                                // nonsense reading
    CHECK(waitPublishes(4, 320000));
    CHECK(num(last(), "lv") == -1);
    g_lipoV = 4.18f;
    CHECK(waitPublishes(5, 320000));
    CHECK(num(last(), "lv") == 4180);
}

// Low mode sleeps 5 minutes, so the modem must stay on (network standby):
// Particle says never to turn it off for sleeps under 10 minutes.
static void t_sleep_network() {
    g_soc = 45;
    setup();
    CHECK(runUntil([] { return g_sleeps >= 3; }, 25 * 60000));
    CHECK(LOW_SLEEP_KEEPS_NETWORK);
    CHECK(g_sleepKeptNetwork.size() == 3);
    for (bool kept : g_sleepKeptNetwork) CHECK(kept);
}

static void t_no_gauge() {
    g_soc = -1;
    setup();
    CHECK(powerMode == MODE_LOW);
    CHECK(waitPublishes(1, 80000));
    show(g_published[0]);
    CHECK(num(last(), "b") == -1 && num(last(), "mv") == -1);
}

static void t_grouping() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    car(w0 + 10000, 4, 30.0f, 0.0f, 900);          // 0.9 s apart: one vehicle
    car(w0 + 20000, 4, 30.0f, 0.0f, 1100);         // 1.1 s apart: four 1-reading blips (not counted)
    car(w0 + 40000, 3, 25.0f, 0.0f);               // direction flips with no gap: two vehicles
    car(w0 + 40450, 3, -25.0f, 0.0f);
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    CHECK(num(sect(last(), "in"), "n") == 2);
    CHECK(num(sect(last(), "out"), "n") == 1);
    CHECK(num(last(), "q") == 4);
}

static void t_overrun() {
    g_soc = 45;
    setup();
    runUntil([] { return state == STATE_COLLECT; }, 10000);
    unsigned long w0 = windowStartMs;
    car(w0 + 58000, 30, 20.0f, 0.1f);             // still in view when the 60 s window ends
    CHECK(waitPublishes(1, 80000));
    show(g_published[0]);
    CHECK(num(sect(last(), "in"), "n") == 1);
    CHECK(num(sect(last(), "in"), "max") == 23);   // peak 22.9: the whole vehicle was kept
    CHECK(g_published[0].ms - w0 >= 58000 + 29 * 150 + VEHICLE_GAP_MS);
}

static void t_led() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    car(w0 + 10000, 6, 30.0f, 0.0f);
    car(w0 + 20000, 6, -30.0f, 0.0f);
    CHECK(!RGB.controlled());
    runUntil([] { return RGB.controlled(); }, 15000);
    CHECK(RGB.controlled() && RGB.r == LED_LEVEL && RGB.g == 0 && RGB.b == 0);
    runUntil([] { return !RGB.controlled(); }, 5000);
    CHECK(!RGB.controlled());
    runUntil([] { return RGB.controlled(); }, 15000);
    CHECK(RGB.controlled() && RGB.r == 0 && RGB.g == 0 && RGB.b == LED_LEVEL);
    runUntil([] { return !RGB.controlled(); }, 5000);
    CHECK(!RGB.controlled());
}

static void t_units() {
    float v;
    CHECK(parseSpeedLine("\"mps\",-1.2", v) && fabsf(v + 2.6843f) < 1e-3f);
    CHECK(parseSpeedLine("\"mph\",23.4", v) && fabsf(v - 23.4f) < 1e-4f);
    CHECK(parseSpeedLine("\"kmph\",50", v) && fabsf(v - 31.0686f) < 1e-3f);
    CHECK(parseSpeedLine("12.5", v) && fabsf(v - 12.5f) < 1e-4f);
    CHECK(!parseSpeedLine("\"m\",2.0", v));
    CHECK(!parseSpeedLine("\"ft\",6.5", v));
    CHECK(!parseSpeedLine("{\"Product\" : \"OPS243-C\"}", v));
    CHECK(!parseSpeedLine("?V\"mps\",0.8", v));
    CHECK(!parseSpeedLine("", v));

    g_soc = 80;
    setup();
    CHECK(std::find(Serial1.sent.begin(), Serial1.sent.end(), std::string("US")) != Serial1.sent.end());
    unsigned long w0 = g_ms;
    // the real OPS243-C stream: m/s speeds and distances interleaved ~70 ms apart
    const char *seq[] = {"\"m\",2.0", "\"mps\",9.4", "\"m\",1.9", "\"mps\",11.0", "\"m\",1.7",
                         "\"mps\",11.7", "\"m\",1.5", "\"mps\",11.2", "\"m\",1.4"};
    for (int i = 0; i < 9; i++) at(w0 + 10000 + i * 70, seq[i]);
    for (int i = 0; i < 20; i++) at(w0 + 15000 + i * 70, "\"m\",2.0");   // distance only
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    CHECK(num(sect(last(), "in"), "n") == 1);
    CHECK(num(sect(last(), "in"), "max") == 26);   // 11.7 m/s = 26.2 mph
}

static void t_vehicles() {
    // The list is sent while it fits in the device's event limit (782 B on SARA-R410M).
    g_soc = 80; g_maxEvent = 782;
    setup();
    unsigned long w0 = g_ms;
    for (int i = 0; i < 40; i++) car(w0 + 1000 + i * 5000, 3, (i % 2 ? -1 : 1) * (22.0f + i % 15), 0.0f);
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    auto v = veh(last());
    CHECK(v.size() == 40);
    CHECK(v.size() == 40 && v[0] == std::make_pair(1L, 22L) && v[1] == std::make_pair(6L, -23L) && v[39].first == 196);
    CHECK(last().size() <= 782);
    long in = num(sect(last(), "in"), "n"), out = num(sect(last(), "out"), "n");
    CHECK(in + out == 40);

    // A window with more vehicles than fit: summary and histograms only.
    w0 = windowStartMs;
    for (int i = 0; i < 90; i++) car(w0 + 1000 + i * 3000, 3, 100.0f + i % 20, 0.0f);   // 3-digit speeds
    CHECK(waitPublishes(2, 330000));
    show(g_published[1]);
    CHECK(!has(last(), "veh"));
    CHECK(has(last(), "h"));
    CHECK(num(sect(last(), "in"), "n") == 90);
    CHECK(last().size() <= 782);
}

// ============================================================================
// millis() wraparound
// The whole suite also runs with millis() starting just below the wrap (see
// main()); these tests put the wrap at the moments that matter.
// ============================================================================

// Normal mode: the wrap falls mid-window, while a vehicle is in view.
static void t_wrap_vehicle() {
    g_soc = 80;
    startClockBeforeWrap(200000);
    setup();
    unsigned long w0 = g_ms, toWrap = 0UL - w0;    // ms from the window start to the wrap
    CHECK(toWrap > 150000 && toWrap < 250000);
    int reads0 = g_gauge.updateCalls;
    car(w0 + 10000, 3, 25.0f, 0.0f);
    car(w0 + toWrap - 450, 7, 30.0f, 0.5f);        // readings from 450 ms before to 450 ms after the wrap
    car(w0 + toWrap + 30000, 3, -40.0f, 0.0f);
    runTo(w0 + toWrap - 440);
    CHECK(RGB.controlled() && RGB.r == LED_LEVEL);
    runTo(w0 + toWrap + 460);                      // last reading, after the wrap
    CHECK(RGB.controlled() && openVehicle.active && openVehicle.reads == 7);
    runTo(w0 + toWrap + 450 + 900);
    CHECK(RGB.controlled());                       // under 1 s since the last reading
    runTo(w0 + toWrap + 450 + 1100);
    CHECK(!RGB.controlled());                      // LED handed back 1 s after the last reading
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    unsigned long publishedAt = g_published[0].ms - w0;
    CHECK(publishedAt >= 300000 && publishedAt <= 300100);   // the window ended on time
    int reads = g_gauge.updateCalls - reads0;
    printf("  %d gauge reads in the window\n", reads);
    CHECK(reads >= 29 && reads <= 33);             // every 10 s, also across the wrap
    const std::string &j = last();
    CHECK(num(j, "w") == 300);
    CHECK(num(j, "t") == (long)unixAt(w0));
    CHECK(num(sect(j, "in"), "n") == 2 && num(sect(j, "in"), "max") == 33);
    CHECK(num(sect(j, "out"), "n") == 1 && num(sect(j, "out"), "max") == 40);
    auto v = veh(j);
    CHECK(v.size() == 3);
    if (v.size() == 3) {
        CHECK(v[0].second == 25 && labs(v[0].first - 10) <= 1);
        CHECK(v[1].second == 33 && labs(v[1].first - (long)((toWrap - 450) / 1000)) <= 1);
        CHECK(v[2].second == -40 && labs(v[2].first - (long)((toWrap + 30000) / 1000)) <= 1);
    }
    // the next window starts after the wrap and is 300 s long too
    CHECK(waitPublishes(2, 320000));
    CHECK(g_published[1].ms - g_published[0].ms >= 300000 && g_published[1].ms - g_published[0].ms <= 300100);
    CHECK(num(last(), "w") == 300);
}

// Normal mode: the window ends 200 ms before the wrap with a vehicle in view;
// the firmware must wait for it to leave (after the wrap), not end at once or never.
static void t_wrap_window() {
    g_soc = 80;
    startClockBeforeWrap(400000);
    setup();
    restartWindowAt(0UL - 300200);
    unsigned long w0 = g_ms;
    car(w0 + 300000 - 1500, 21, 30.0f, 0.1f);      // in view from 1.5 s before to 1.5 s after the window end
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    unsigned long publishedAt = g_published[0].ms - w0;
    CHECK(publishedAt >= 302500 && publishedAt <= 302600);   // last reading + 1 s
    CHECK(num(sect(last(), "in"), "n") == 1 && num(sect(last(), "in"), "max") == 32);
    CHECK(num(last(), "w") == 302);
}

// Normal mode: the overrun cap (10 s) expires after the wrap.
static void t_wrap_overrun_cap() {
    g_soc = 80;
    startClockBeforeWrap(400000);
    setup();
    restartWindowAt(0UL - 305000);                 // window ends 5 s before the wrap
    unsigned long w0 = g_ms;
    car(w0 + 299000, 200, 30.0f, 0.0f);            // in view for 30 s
    CHECK(waitPublishes(1, 330000));
    show(g_published[0]);
    unsigned long publishedAt = g_published[0].ms - w0;
    CHECK(publishedAt >= 310000 && publishedAt <= 310100);   // window + WINDOW_OVERRUN_MS
    CHECK(num(last(), "w") == 310);
    CHECK(num(sect(last(), "in"), "n") == 1);
}

// Low mode, offline: the 6-minute connect timeout and the sleep that follows
// cross the wrap (and, in the wrap variants, every other phase does).
static void t_low_offline() {
    g_soc = 45; g_connected = false;
    setup();
    CHECK(powerMode == MODE_LOW && state == STATE_WAIT_CONNECTED);
    unsigned long s0 = stateTime;
    CHECK(runUntil([] { return g_sleeps >= 1; }, 400000));
    CHECK(g_lastSleepAt - s0 >= 360000 && g_lastSleepAt - s0 <= 360100);
    CHECK(g_radarPinWhenSleeping == LOW);
    unsigned long wake = g_ms;
    CHECK(state == STATE_WAIT_CONNECTED);
    CHECK(runUntil([] { return g_sleeps >= 2; }, 400000));
    CHECK(g_lastSleepAt - wake >= 360000 && g_lastSleepAt - wake <= 360100);
    CHECK(g_published.empty());
    g_connected = true;                            // connects after the second wake
    runUntil([] { return state == STATE_RADAR_WARMUP; }, 1000);
    unsigned long warm = g_ms;
    runUntil([] { return state == STATE_COLLECT; }, 5000);
    CHECK(g_ms - warm >= RADAR_BOOT_MS && g_ms - warm <= RADAR_BOOT_MS + 200);   // + radar set-up
    car(g_ms + 30000, 4, 33.0f, 0.0f);
    CHECK(waitPublishes(1, 70000));
    show(g_published[0]);
    CHECK(num(last(), "w") == 60 && num(last(), "m") == 1);
    CHECK(num(sect(last(), "in"), "n") == 1);
}

// Firmware update events, delivered through the handler the firmware registered.
static void otaEvent(unsigned p) { if (g_sysHandler && (g_sysHandlerEvents & firmware_update)) g_sysHandler(firmware_update, (int)p); }
static void otaBegin() { g_otaRunning = true; otaEvent(firmware_update_begin); }
static void otaProgress() { if (g_otaRunning) otaEvent(firmware_update_progress); }
static void otaFail() { if (g_otaRunning) { g_otaRunning = false; otaEvent(firmware_update_failed); } }
// Device OS marks a reset pending as soon as the update is installed.
static void otaComplete() { if (g_otaRunning) { g_otaRunning = false; otaEvent(firmware_update_complete); g_resetPending = true; } }
static void otaProgressEvery(unsigned long from, unsigned long to, unsigned long step) {
    for (unsigned long t = from; (long)(to - t) > 0; t += step) atDo(t, otaProgress);
}
static bool restarted() { return !g_restarts.empty(); }

// Low mode: an update download holds off the sleep until it ends, or until it
// stalls for otaIdleTimeout.
static void t_firmware_update_wait() {
    g_soc = 45;
    setup();
    CHECK(waitPublishes(1, 80000));
    CHECK(state == STATE_SLEEP);
    otaBegin();
    runFor(100000);
    CHECK(g_sleeps == 0);                          // stays awake while the update runs
    CHECK(state == STATE_FIRMWARE_UPDATE && g_pin[D2] == LOW);
    otaFail();                                     // failed: nothing to install, so sleep
    CHECK(runUntil([] { return g_sleeps >= 1; }, 1000));
    CHECK(!restarted());

    CHECK(waitPublishes(2, 80000));
    CHECK(state == STATE_SLEEP);
    otaBegin();                                    // then no progress at all
    unsigned long b0 = g_ms;
    tick();
    CHECK(state == STATE_FIRMWARE_UPDATE);
    CHECK(runUntil([] { return g_sleeps >= 2; }, 200000));
    unsigned long waited = g_lastSleepAt - b0;
    CHECK(waited >= (unsigned long)otaIdleTimeout.count() && waited <= (unsigned long)otaIdleTimeout.count() + 100);
    CHECK(!g_otaRunning);                          // the sleep cancelled it (it resumes next wake)
}

// Low mode: an update that starts during the 1-minute window and takes 4 more
// minutes. The Boron stays awake with the radar off, then restarts right away:
// the window's survey went out first, with every vehicle.
static void t_ota_low() {
    g_soc = 45;
    setup();
    CHECK(runUntil([] { return state == STATE_COLLECT; }, 10000));
    unsigned long w0 = windowStartMs;
    car(w0 + 10000, 4, 30.0f, 0.0f);
    car(w0 + 40000, 4, -28.0f, 0.0f);
    atDo(w0 + 20000, otaBegin);
    otaProgressEvery(w0 + 25000, w0 + 300000, 5000);
    atDo(w0 + 150000, [] { CHECK(state == STATE_FIRMWARE_UPDATE && g_pin[D2] == LOW && g_sleeps == 0); });
    atDo(w0 + 300000, otaComplete);
    CHECK(runUntil(restarted, 600000));
    show(g_published[0]);
    CHECK(g_sleeps == 0);
    CHECK(g_published.size() == 1 && veh(g_published[0].data).size() == 2);
    CHECK(g_restarts[0].kind == RESTART_UPDATE);
    CHECK(g_restarts[0].ms - (w0 + 300000) <= 20);   // restarted as soon as it was installed
    CHECK((long)(g_restarts[0].ms - g_published[0].ms) > 0);
    CHECK(state == STATE_RESETTING && g_pin[D2] == LOW);
    // If Device OS doesn't restart, the firmware does it after a minute.
    runFor(RESET_FALLBACK_MS + 100);
    CHECK(g_restarts.size() == 2 && g_restarts[1].kind == RESTART_USER);
}

// Low mode: a download that never finishes keeps the Boron awake for at most
// otaMaxWait after the window, then it sleeps (cancelling it). After the next
// wake the download resumes and completes, and the Boron restarts.
static void t_ota_cap() {
    g_soc = 45;
    setup();
    CHECK(runUntil([] { return state == STATE_COLLECT; }, 10000));
    unsigned long w0 = windowStartMs;
    atDo(w0 + 30000, otaBegin);
    otaProgressEvery(w0 + 35000, w0 + 3600000, 5000);   // only while a download runs
    CHECK(runUntil([] { return state == STATE_FIRMWARE_UPDATE; }, 70000));
    unsigned long u0 = stateTime;
    CHECK(runUntil([] { return g_sleeps >= 1; }, 15 * 60000));
    unsigned long waited = g_lastSleepAt - u0;
    printf("  awake %lu s after the window for the download\n", waited / 1000);
    CHECK(waited >= (unsigned long)otaMaxWait.count() && waited <= (unsigned long)otaMaxWait.count() + 100);
    CHECK(g_radarPinWhenSleeping == LOW);
    CHECK(!restarted());
    // next wake: resumes and completes within the window
    CHECK(runUntil([] { return state == STATE_COLLECT; }, 30000));
    unsigned long w1 = windowStartMs;
    atDo(w1 + 5000, otaBegin);
    otaProgressEvery(w1 + 6000, w1 + 20000, 2000);
    atDo(w1 + 20000, otaComplete);
    CHECK(runUntil(restarted, 120000));
    CHECK(g_sleeps == 1);
    CHECK(g_restarts[0].kind == RESTART_UPDATE && g_published.size() == 2);
    CHECK(g_restarts[0].ms - g_published.back().ms <= 20);   // unsigned: also fails if the restart came first
}

// Normal mode: an update installed mid-window restarts the Boron only after the
// window's survey is published.
static void t_reset_hold() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    CHECK(g_resetEnabled == false);                // System.disableReset() in setup()
    car(w0 + 10000, 4, 30.0f, 0.0f);
    car(w0 + 100000, 4, -31.0f, 0.0f);
    car(w0 + 200000, 4, 33.0f, 0.0f);
    atDo(w0 + 30000, otaBegin);
    otaProgressEvery(w0 + 32000, w0 + 60000, 2000);
    atDo(w0 + 60000, otaComplete);
    runTo(w0 + 299000);
    CHECK(!restarted() && resetWaiting && g_pin[D2] == HIGH);   // still counting
    CHECK(waitPublishes(1, 5000));
    CHECK(runUntil(restarted, 1000));
    show(g_published[0]);
    CHECK(veh(g_published[0].data).size() == 3);
    CHECK(g_restarts[0].kind == RESTART_UPDATE && g_restarts[0].ms - g_published[0].ms <= 20);
    CHECK(state == STATE_RESETTING && g_pin[D2] == LOW);
}

// Normal mode: the link drops after the update is installed, so publishes fail.
// The restart waits; when the link is back, the merged survey goes out with
// every vehicle, then the Boron restarts.
static void t_reset_defer() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    atDo(w0 + 20000, otaBegin);
    atDo(w0 + 30000, otaComplete);
    atDo(w0 + 100000, [] { g_connected = false; });
    for (int i = 0; i < 12; i++) car(w0 + 120000 + i * 60000, 3, 25.0f + i, 0.0f);
    atDo(w0 + 12 * 60000, [] { g_connected = true; });
    CHECK(runUntil(restarted, 20 * 60000));
    CHECK(g_published.size() == 1);
    show(g_published[0]);
    CHECK(veh(g_published[0].data).size() == 12);
    CHECK(num(g_published[0].data, "w") >= 900 && num(g_published[0].data, "w") <= 905);   // 3 windows (+ overruns)
    CHECK(g_restarts[0].ms - g_published[0].ms <= 20);
}

// Normal mode: the link never comes back. The restart waits resetDeferMax for
// a publish, then goes ahead at the next window end (the unsent counts are lost).
static void t_reset_limit() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    atDo(w0 + 20000, otaBegin);
    atDo(w0 + 30000, otaComplete);
    atDo(w0 + 100000, [] { g_connected = false; });
    for (int i = 0; i < 30; i++) car(w0 + 120000 + i * 60000, 3, 25.0f + i % 10, 0.0f);
    CHECK(runUntil(restarted, 60 * 60000));
    unsigned long at = g_restarts[0].ms - w0;
    printf("  restarted %lu s after the update was installed\n", (at - 30000) / 1000);
    CHECK(at >= 30000 + (unsigned long)resetDeferMax.count() * 1000 && at <= 35 * 60000UL + 10000);   // 7 windows (+ overruns)
    CHECK(g_published.empty() && g_restarts[0].kind == RESTART_UPDATE);
}

// Device OS asks for a restart that isn't an update (cloud settings changed):
// it has disconnected and reconnects only after the restart, so no publish can
// succeed. The Boron restarts at the window end instead of waiting resetDeferMax.
static void t_reset_not_update() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    car(w0 + 10000, 3, 30.0f, 0.0f);
    atDo(w0 + 60000, [] { g_connected = false; g_resetPending = true; });
    CHECK(runUntil(restarted, 40 * 60000));
    unsigned long at = g_restarts[0].ms - w0;
    printf("  restarted %lu s after the window started\n", at / 1000);
    CHECK(at >= 300000 && at <= 300100);
    CHECK(g_published.empty() && state == STATE_RESETTING && g_pin[D2] == LOW);
}

// Low mode: the window's publish fails after an update is installed. The Boron
// sleeps with the counts kept, publishes them merged at the next wake, then restarts.
static void t_reset_hold_low() {
    g_soc = 45; g_failPublishAt = 0;
    setup();
    CHECK(runUntil([] { return state == STATE_COLLECT; }, 10000));
    unsigned long w0 = windowStartMs;
    car(w0 + 5000, 4, 30.0f, 0.0f);
    atDo(w0 + 10000, otaBegin);
    atDo(w0 + 40000, otaComplete);
    CHECK(runUntil([] { return g_sleeps >= 1; }, 80000));
    CHECK(!restarted() && g_failedPublishes.size() == 1);
    CHECK(runUntil(restarted, 8 * 60000));
    CHECK(g_sleeps == 1 && g_published.size() == 1);
    show(g_published[0]);
    CHECK(num(g_published[0].data, "w") == 120 && veh(g_published[0].data).size() == 1);
    CHECK(g_restarts[0].ms - g_published[0].ms <= 20);
}

// Updates are turned off at a critically low battery (< 15 %), but never for long.
static void t_update_hold() {
    // Offline: never turned off (Device OS wants a cloud connection for it).
    // The link drops during the first window, and the battery reads 10 % at its end.
    g_soc = 30;
    setup();
    CHECK(runUntil([] { return state == STATE_COLLECT; }, 10000));
    g_soc = 10; g_connected = false;
    runFor(3 * 3600000UL);
    CHECK(g_sleeps >= 5 && batteryCritical());
    CHECK(g_updatesEnabled && g_updateFlagChanges.empty());
    // Online at 10 %: off as soon as it connects.
    g_connected = true;
    CHECK(runUntil([] { return !g_updatesEnabled; }, 15 * 60000));
    CHECK(g_disableUpdatesOffline == 0);
    unsigned long off = g_ms;
    // Still 10 % a day later: back on after updatesOffMax, at the next wake.
    CHECK(runUntil([] { return g_updatesEnabled; }, 26 * 3600000UL));
    unsigned long offFor = (g_ms - off) / 1000, on = g_ms;
    printf("  off for %lu s at 10 %%\n", offFor);
    CHECK(offFor >= (unsigned long)updatesOffMax.count() && offFor <= (unsigned long)updatesOffMax.count() + 15 * 60);
    // ... and stays on for at least updatesOnMin before going off again.
    CHECK(runUntil([] { return !g_updatesEnabled; }, 3 * 3600000UL));
    unsigned long onFor = (g_ms - on) / 1000;
    printf("  then on for %lu s\n", onFor);
    CHECK(onFor >= (unsigned long)updatesOnMin.count() && onFor <= (unsigned long)updatesOnMin.count() + 15 * 60);
    // Charged to 21 %: on at the next window.
    g_soc = 21;
    CHECK(runUntil([] { return g_updatesEnabled; }, 15 * 60000));
    // Back to 10 % (after updatesOnMin), then the gauge stops answering: on again.
    g_soc = 10;
    CHECK(runUntil([] { return !g_updatesEnabled; }, 3 * 3600000UL));
    g_soc = -1;
    CHECK(runUntil([] { return g_updatesEnabled; }, 15 * 60000));
    // Back to 10 %, off; an update is waiting in the cloud (product release).
    g_soc = 10;
    CHECK(runUntil([] { return !g_updatesEnabled; }, 3 * 3600000UL));
    g_updatesPending = true;
    g_soc = 25;
    CHECK(runUntil([] { return g_updatesEnabled; }, 15 * 60000));
    unsigned long enabledAt = g_ms;
    int sleeps = g_sleeps;
    // The cloud sends it once updates are on; it starts 90 s later.
    atDo(g_ms + 90000, [] { g_updatesPending = false; otaBegin(); });
    otaProgressEvery(g_ms + 95000, g_ms + 200000, 5000);
    atDo(g_ms + 200000, otaComplete);
    CHECK(runUntil(restarted, 10 * 60000));
    CHECK(g_sleeps == sleeps);
    CHECK(g_restarts[0].ms - enabledAt >= 200000 && g_restarts[0].kind == RESTART_UPDATE);
}

// The low-battery hold never turns updates off while a download is running:
// the battery reads 10 % at the window end during a download, and updates go
// off only after the download has ended (at the next connection).
static void t_update_hold_download() {
    g_soc = 30;
    setup();
    CHECK(runUntil([] { return state == STATE_COLLECT; }, 10000));
    unsigned long w0 = windowStartMs;
    atDo(w0 + 20000, otaBegin);
    otaProgressEvery(w0 + 25000, w0 + 200000, 5000);
    atDo(w0 + 30000, [] { g_soc = 10; });
    atDo(w0 + 200000, otaFail);
    CHECK(runUntil([] { return state == STATE_FIRMWARE_UPDATE; }, 70000));
    CHECK(batteryCritical() && g_updatesEnabled && g_published.size() == 1);
    CHECK(runUntil([] { return !g_updatesEnabled; }, 15 * 60000));
    CHECK(!g_updateFlagChanges.empty() && (long)(g_updateFlagChanges[0].first - (w0 + 200000)) > 0);
    CHECK(g_sleeps == 1);
}

// Low mode: updates turned back on with one waiting, but it never starts: the
// Boron waits otaPendingWait for it, then sleeps. The second time it starts
// 20 s later and fails 20 s after that: the Boron sleeps then.
static void t_update_pending_wait() {
    g_soc = 10;
    setup();
    CHECK(runUntil([] { return !g_updatesEnabled; }, 15 * 60000));
    g_updatesPending = true;
    g_soc = 25;
    CHECK(runUntil([] { return g_updatesEnabled; }, 15 * 60000));
    unsigned long enabledAt = g_ms;
    int sleeps = g_sleeps;
    CHECK(runUntil([&sleeps] { return g_sleeps > sleeps; }, 10 * 60000));
    unsigned long waited = g_lastSleepAt - enabledAt;
    CHECK(waited >= (unsigned long)otaPendingWait.count() && waited <= (unsigned long)otaPendingWait.count() + 100);

    g_soc = 10;
    CHECK(runUntil([] { return !g_updatesEnabled; }, 3 * 3600000UL));
    g_updatesPending = true;
    g_soc = 25;
    CHECK(runUntil([] { return g_updatesEnabled; }, 15 * 60000));
    enabledAt = g_ms;
    sleeps = g_sleeps;
    atDo(g_ms + 20000, otaBegin);
    otaProgressEvery(g_ms + 25000, g_ms + 40000, 5000);
    atDo(g_ms + 40000, otaFail);
    CHECK(runUntil([&sleeps] { return g_sleeps > sleeps; }, 10 * 60000));
    waited = g_lastSleepAt - enabledAt;
    printf("  download failed after 40 s: asleep %lu s after updates came back on\n", waited / 1000);
    CHECK(waited >= 40000 && waited < (unsigned long)otaPendingWait.count() - 60000);
}

static int callFunction(const char *name, const char *arg) {
    auto f = g_functions.find(name);
    if (f == g_functions.end()) { printf("  no function %s\n", name); failures++; return -999; }
    return f->second(String(arg));
}

// The "awake" cloud function keeps a low-mode Boron awake, running 5-minute
// windows, for the minutes asked (at most 120), then lets it sleep again.
static void t_awake() {
    g_soc = 45;
    setup();
    CHECK(g_functions.count("awake") == 1 && !g_functionAfterConnect);
    for (const char *bad : {"", "abc", "-5", "5x", "1e3"}) CHECK(callFunction("awake", bad) == -1);
    CHECK(runUntil([] { return g_sleeps >= 1; }, 80000));
    // It can only be called while the Boron is online: during the next window.
    CHECK(runUntil([] { return state == STATE_COLLECT; }, 400000));
    CHECK(callFunction("awake", "30") == 30);
    unsigned long a0 = g_ms;
    size_t n = g_published.size();
    CHECK(runUntil([] { return g_sleeps >= 2; }, 40 * 60000));
    unsigned long awake = g_lastSleepAt - a0;
    printf("  awake for %lu s\n", awake / 1000);
    CHECK(awake >= 30 * 60000UL && awake <= 36 * 60000UL);
    CHECK(g_published.size() - n >= 6);
    for (size_t i = n + 1; i < g_published.size(); i++) {
        CHECK(num(g_published[i].data, "m") == 0 && num(g_published[i].data, "w") == 300);
    }
    CHECK(powerMode == MODE_LOW);
    CHECK(callFunction("awake", "500") == 120);    // capped
    CHECK(callFunction("awake", "0") == 0);        // ends it
    CHECK(!stayAwakeActive());
    CHECK(callFunction("awake", "60") == 60);
    g_soc = 10;
    CHECK(runUntil([] { return batteryCritical(); }, 15 * 60000));
    CHECK(!stayAwakeActive());                     // a critical battery ends it
    CHECK(callFunction("awake", "30") == -2);      // battery too low
}

// ============================================================================
// Status event and crash-loop protection
// ============================================================================
static std::string expectedStatus(int rr, unsigned long rd, int cc, int rm, int b, int m) {
    char buf[160];
    snprintf(buf, sizeof buf, "{\"fw\":%d,\"os\":\"6.4.1\",\"rr\":%d,\"rd\":%lu,\"cc\":%d,\"rm\":%d,\"b\":%d,\"m\":%d}",
             FIRMWARE_VERSION, rr, rd, cc, rm, b, m);
    return buf;
}

// Normal mode: one ops_status per boot, at the first publish; retried after a failure.
static void t_status() {
    g_soc = 80; g_resetReason = RESET_REASON_PANIC; g_resetReasonData = 1; g_featureResetInfo = true;
    g_failOtherPublishes = 1;
    setup();
    CHECK(waitPublishes(1, 320000));
    CHECK(g_otherEvents.empty() && g_otherFailed.size() == 1);
    CHECK(health.crashes == 0);                    // a survey was published: healthy run
    CHECK(waitPublishes(2, 320000));
    CHECK(g_otherEvents.size() == 1);
    if (!g_otherEvents.empty()) {
        printf("  %s: %s\n", g_otherEvents[0].name.c_str(), g_otherEvents[0].data.c_str());
        CHECK(g_otherEvents[0].name == "ops_status");
        CHECK(g_otherEvents[0].data == expectedStatus(RESET_REASON_PANIC, 1, 1, 0, 80, 0));
    }
    runFor(3600000);
    CHECK(g_otherEvents.size() == 1);              // once per boot
}

// Low mode: the status goes out as soon as the cloud is connected, before the
// radar warms up, and only once across many wakes.
static void t_status_low() {
    g_soc = 45; g_resetReason = RESET_REASON_UPDATE; g_featureResetInfo = true;
    setup();
    tick();
    CHECK(state == STATE_RADAR_WARMUP && g_otherEvents.size() == 1);
    if (!g_otherEvents.empty()) CHECK(g_otherEvents[0].data == expectedStatus(RESET_REASON_UPDATE, 0, 0, 0, 45, 1));
    runFor(3600000);
    CHECK(g_sleeps >= 5 && g_otherEvents.size() == 1);
}

// ---- boot simulator ------------------------------------------------------------
// Each boot runs in a child process with fresh firmware globals, except retained
// memory, which is copied from the end of the previous boot, as on the Boron.
extern char __start_retained_user[], __stop_retained_user[];
enum { END_SCENARIO = 100, END_CRASH = 101 };
struct BootShared {
    unsigned char mem[4096];
    size_t len;
    bool featureResetInfo;
    unsigned long ms;
    int kind;
    uint32_t data;
    int failures;
};
static BootShared *bootShared;
static unsigned long g_bootStartMs;
struct Boot { int kind; uint32_t data; unsigned long ms; };

static void bootInit() {
    bootShared = (BootShared *)mmap(nullptr, sizeof(BootShared), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (bootShared == MAP_FAILED) { perror("mmap"); exit(2); }
    memset(bootShared, 0, sizeof *bootShared);
    bootShared->len = (size_t)(__stop_retained_user - __start_retained_user);
    if (bootShared->len > sizeof bootShared->mem) { printf("retained section too big\n"); exit(2); }
}
[[noreturn]] static void bootEnd(int kind, uint32_t data) {
    g_restartHook = nullptr;
    checkAllPublishes();
    memcpy(bootShared->mem, __start_retained_user, bootShared->len);
    bootShared->featureResetInfo = g_featureResetInfo;
    bootShared->ms = g_ms;
    bootShared->kind = kind;
    bootShared->data = data;
    bootShared->failures = failures;
    fflush(stdout);
    _exit(0);
}
static void bootRestartHook(int kind, uint32_t data) { bootEnd(kind, data); }
[[noreturn]] static void crashNow() { bootEnd(END_CRASH, 0); }    // a panic here

static int reasonAfter(const Boot &b) {
    switch (b.kind) {
    case RESTART_USER: return RESET_REASON_USER;
    case RESTART_UPDATE: return RESET_REASON_UPDATE;
    case RESTART_WATCHDOG: return RESET_REASON_WATCHDOG;
    case END_CRASH: return RESET_REASON_PANIC;
    default: return RESET_REASON_POWER_DOWN;
    }
}
static Boot boot(int reason, uint32_t data, const std::function<void()> &scenario) {
    g_resetReason = reason;
    g_resetReasonData = data;
    g_featureResetInfo = bootShared->featureResetInfo;
    bootShared->kind = 0;
    fflush(stdout);
    pid_t pid = fork();
    if (pid < 0) { perror("fork"); exit(2); }
    if (pid == 0) {
        memcpy(__start_retained_user, bootShared->mem, bootShared->len);
        g_restartHook = bootRestartHook;
        g_bootStartMs = g_ms;
        setup();
        scenario();
        bootEnd(END_SCENARIO, 0);
    }
    int status = 0;
    waitpid(pid, &status, 0);
    if (!WIFEXITED(status) || bootShared->kind == 0) { printf("  FAIL: simulated boot crashed (status %d)\n", status); failures++; }
    failures += bootShared->failures;
    g_ms = bootShared->ms;
    return {bootShared->kind, bootShared->data, bootShared->ms};
}
static Boot bootAfter(const Boot &prev, const std::function<void()> &scenario) {
    return boot(reasonAfter(prev), prev.kind == RESTART_USER ? prev.data : 0, scenario);
}
// The retained state the last boot left, read into this process's copy.
static const BootHealth &retainedHealth() {
    memcpy(__start_retained_user, bootShared->mem, bootShared->len);
    return health;
}

// Three crashes in a row: recovery mode (radar off, online, status with rm:1)
// for 30 minutes, then a normal restart with a fresh count.
static void t_crash_loop() {
    g_soc = 80;
    bootInit();
    Boot b = boot(RESET_REASON_POWER_DOWN, 0, [] { CHECK(!recoveryMode && health.crashes == 0); runFor(5000); crashNow(); });
    CHECK(b.kind == END_CRASH);
    for (int i = 1; i <= 2; i++) {
        b = bootAfter(b, [i] { CHECK(!recoveryMode && health.crashes == i && state == STATE_COLLECT); runFor(5000); crashNow(); });
    }
    unsigned long r0 = g_ms;
    b = bootAfter(b, [] {
        CHECK(recoveryMode && state == STATE_RECOVERY);
        CHECK(g_pin[D2] == LOW && Serial1.sent.empty() && g_gauge.beginCalls == 0);
        CHECK(g_resetEnabled && g_updatesEnabled && Watchdog.started);
        runFor(60000);
        CHECK(g_otherEvents.size() == 1 && g_published.empty());
        if (!g_otherEvents.empty()) {
            printf("  recovery: %s\n", g_otherEvents[0].data.c_str());
            CHECK(g_otherEvents[0].data == expectedStatus(RESET_REASON_PANIC, 0, 3, 1, -1, 1));
        }
        runFor(40 * 60000);
        CHECK(false);                              // should have restarted
    });
    CHECK(b.kind == RESTART_USER && b.data == RECOVERY_DONE_DATA);
    CHECK(b.ms - r0 >= (unsigned long)recoveryTime.count() && b.ms - r0 <= (unsigned long)recoveryTime.count() + 100);
    // Normal again, with a fresh count; a healthy run (a survey published) clears it.
    b = bootAfter(b, [] {
        CHECK(!recoveryMode && health.crashes == 0 && g_resetReason == RESET_REASON_USER);
        CHECK(waitPublishes(1, 320000));
        crashNow();
    });
    b = bootAfter(b, [] { CHECK(!recoveryMode && health.crashes == 1); CHECK(waitPublishes(1, 320000)); CHECK(health.crashes == 0); crashNow(); });
    b = bootAfter(b, [] { CHECK(!recoveryMode && health.crashes == 1); runFor(2000); crashNow(); });
    CHECK(retainedHealth().crashes == 1);
}

// A crash in recovery mode starts a second recovery mode of 2 hours ("rm":2); a
// crash in that one goes back to a normal start with a fresh count. Every stage
// ends by itself (Device OS safe mode wouldn't: it lasts until the next reset).
// Watchdog resets count as crashes; power-downs don't.
static void t_crash_twice() {
    g_soc = 80;
    bootInit();
    Boot b = boot(RESET_REASON_PANIC, 1, [] { CHECK(health.crashes == 1); runFor(2000); crashNow(); });
    b = boot(RESET_REASON_POWER_DOWN, 0, [] { CHECK(health.crashes == 1 && !recoveryMode); g_publishBlockMs = 9 * 60000; runFor(400000); CHECK(false); });
    CHECK(b.kind == RESTART_WATCHDOG);             // a hung publish
    b = bootAfter(b, [] { CHECK(health.crashes == 2 && !recoveryMode); runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(recoveryMode && health.recovery == 1); runFor(5 * 60000); crashNow(); });
    unsigned long r0 = g_ms;
    b = bootAfter(b, [] {
        CHECK(recoveryMode && health.recovery == 2 && health.crashes == 0 && state == STATE_RECOVERY);
        CHECK(g_pin[D2] == LOW && g_gauge.beginCalls == 0 && g_resetEnabled && g_updatesEnabled);
        runFor(60000);
        CHECK(g_otherEvents.size() == 1);
        if (!g_otherEvents.empty()) {
            printf("  second recovery: %s\n", g_otherEvents[0].data.c_str());
            CHECK(g_otherEvents[0].data == expectedStatus(RESET_REASON_PANIC, 0, 1, 2, -1, 1));
        }
        runFor(3 * 3600000UL);
        CHECK(false);                              // should have restarted
    });
    CHECK(b.kind == RESTART_USER && b.data == RECOVERY_DONE_DATA);
    CHECK(b.ms - r0 >= (unsigned long)recoveryTimeLong.count() && b.ms - r0 <= (unsigned long)recoveryTimeLong.count() + 100);
    // Normal again with a fresh count. The same loop again, with a crash in both
    // recovery modes: then a normal start, with a fresh count.
    b = bootAfter(b, [] { CHECK(!recoveryMode && health.crashes == 0 && health.recovery == 0 && state == STATE_COLLECT); runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(health.crashes == 1); runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(health.crashes == 2); runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(recoveryMode && health.recovery == 1); runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(recoveryMode && health.recovery == 2); runFor(2000); crashNow(); });
    b = bootAfter(b, [] {
        CHECK(!recoveryMode && health.crashes == 0 && health.recovery == 0 && state == STATE_COLLECT);
        CHECK(waitPublishes(1, 320000));
    });
    CHECK(b.kind == END_SCENARIO);
}

// The count starts again after an update, for a new firmware version, and after
// an hour of running; garbage in retained memory is ignored.
static void t_crash_clear() {
    g_soc = 80;
    bootInit();
    Boot b = boot(RESET_REASON_PANIC, 1, [] { runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(health.crashes == 2); runFor(2000); crashNow(); });
    // An update: the count starts again.
    b = boot(RESET_REASON_UPDATE, 0, [] { CHECK(health.crashes == 0 && !recoveryMode); runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(health.crashes == 1); runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(health.crashes == 2); runFor(2000); crashNow(); });
    // Recovery mode takes an update straight away (restarts are allowed).
    b = bootAfter(b, [] {
        CHECK(recoveryMode);
        atDo(g_ms + 60000, otaBegin);
        otaProgressEvery(g_ms + 61000, g_ms + 90000, 1000);
        atDo(g_ms + 90000, otaComplete);
        runFor(5 * 60000);
        CHECK(false);
    });
    CHECK(b.kind == RESTART_UPDATE);
    // In recovery mode, a download still running at the 30-minute mark is waited for.
    b = bootAfter(b, [] { CHECK(health.crashes == 0); runFor(2000); crashNow(); });
    for (int i = 0; i < 2; i++) b = bootAfter(b, [] { runFor(2000); crashNow(); });
    unsigned long r0 = g_ms;
    b = bootAfter(b, [] {
        CHECK(recoveryMode);
        atDo(g_ms + 29 * 60000, otaBegin);
        otaProgressEvery(g_ms + 29 * 60000 + 1000, g_ms + 36 * 60000, 1000);
        atDo(g_ms + 36 * 60000, otaComplete);
        runFor(60 * 60000);
        CHECK(false);
    });
    CHECK(b.kind == RESTART_UPDATE && b.ms - r0 >= 36 * 60000UL);
    // A different firmware version wrote the count: ignored.
    b = bootAfter(b, [] { CHECK(health.crashes == 0 && !recoveryMode); runFor(2000); crashNow(); });
    b = bootAfter(b, [] { CHECK(health.crashes == 1); health.fw = FIRMWARE_VERSION + 1; saveHealth(); crashNow(); });
    b = bootAfter(b, [] { CHECK(health.crashes == 1 && health.fw == FIRMWARE_VERSION); runFor(2000); crashNow(); });
    // Garbage (bad check value): ignored.
    b = bootAfter(b, [] { CHECK(health.crashes == 2); health.check ^= 1; crashNow(); });
    b = bootAfter(b, [] { CHECK(health.crashes == 1); runFor(2000); crashNow(); });
    // Offline, so no publish: an hour of running clears the count.
    b = bootAfter(b, [] {
        CHECK(health.crashes == 2);
        g_connected = false;
        runFor((unsigned long)healthyRunTime.count() - 60000);
        CHECK(health.crashes == 2);
        runFor(120000);
        CHECK(health.crashes == 0);
    });
    CHECK(b.kind == END_SCENARIO && retainedHealth().crashes == 0);
}

// ============================================================================
// Long time offline
// ============================================================================
static std::vector<std::pair<unsigned long, unsigned long>> g_sleepSpans;   // (start, end)
static void recordSleep() { g_sleepSpans.push_back({g_lastSleepAt, g_ms}); }

// Normal mode, offline: every hour, between windows, a 30 s sleep restarts the
// modem, with the radar off; the counts are kept. Online again: no more of them.
static void t_offline_modem() {
    g_soc = 80; g_connected = false;
    g_onWake = recordSleep;
    setup();
    unsigned long w0 = g_ms;
    for (int i = 0; i < 7; i++) car(w0 + 1200000UL + i * 1800000UL, 3, 30.0f, 0.0f);
    int connects = g_connectCalls;
    runFor(12600000UL);                            // 3.5 h
    CHECK(g_sleepSpans.size() == 3 && g_radarPinWhenSleeping == LOW);
    for (size_t i = 0; i < g_sleepSpans.size(); i++) {
        unsigned long from = i ? g_sleepSpans[i - 1].second : w0;
        unsigned long gap = g_sleepSpans[i].first - from;
        printf("  modem restart %zu: %lu s after %s\n", i + 1, gap / 1000, i ? "the last one" : "boot");
        CHECK(gap >= 3600000UL && gap <= 3600000UL + 310000);
        CHECK(g_sleepSpans[i].second - g_sleepSpans[i].first == (unsigned long)std::chrono::milliseconds(offlineCycleSleep).count());
    }
    CHECK(g_connectCalls - connects == 3);         // Particle.connect() after each
    for (bool kept : g_sleepKeptNetwork) CHECK(!kept);   // these sleeps are meant to cycle the modem
    CHECK(g_published.empty() && g_restarts.empty());
    g_connected = true;
    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    CHECK(veh(last()).size() == 7);
    CHECK(num(last(), "w") <= (long)((g_published[0].ms - w0) / 1000) - 3 * 30);
    runFor(2 * 3600000UL);
    CHECK(g_sleepSpans.size() == 3 && g_restarts.empty());
}

// Offline for 24 hours: one restart (the unsent counts are lost), then not again
// until the cloud has been reached. Low mode too.
static void t_offline_reset() {
    g_soc = 80;
    bootInit();
    unsigned long b0 = g_ms;
    Boot b = boot(RESET_REASON_POWER_DOWN, 0, [] { g_connected = false; runFor(26 * 3600000UL); CHECK(false); });
    CHECK(b.kind == RESTART_USER && b.data == OFFLINE_RESET_DATA);
    unsigned long at = (b.ms - b0) / 1000;
    printf("  restarted %lu s after boot\n", at);
    CHECK(at >= (unsigned long)offlineResetTime.count() && at <= (unsigned long)offlineResetTime.count() + 340);
    unsigned long s1 = g_ms;
    b = bootAfter(b, [] {
        CHECK(health.offlineReset == 1 && g_resetReason == RESET_REASON_USER && g_resetReasonData == OFFLINE_RESET_DATA);
        CHECK(health.crashes == 0 && !recoveryMode && state == STATE_COLLECT);
        g_connected = false;
        runFor(30 * 3600000UL);                    // no second restart
        CHECK(g_sleeps >= 29);                     // the hourly modem restarts go on
        g_connected = true;
        CHECK(waitPublishes(1, 320000));
        CHECK(health.offlineReset == 0);
        g_connected = false;
        runFor(26 * 3600000UL);
        CHECK(false);
    });
    CHECK(b.kind == RESTART_USER && b.data == OFFLINE_RESET_DATA);
    CHECK(b.ms - s1 >= (30UL + 24UL) * 3600000UL);  // not during the 30 hours
    if (BENCH_FORCE_NORMAL) return;
    memset(bootShared->mem, 0, bootShared->len);    // a power cut: retained memory lost
    g_soc = 45;
    b0 = g_ms;
    b = boot(RESET_REASON_POWER_DOWN, 0, [] { g_connected = false; runFor(26 * 3600000UL); CHECK(false); });
    CHECK(b.kind == RESTART_USER && b.data == OFFLINE_RESET_DATA);
    at = (b.ms - b0) / 1000;
    printf("  low mode: restarted %lu s after boot\n", at);
    CHECK(at >= (unsigned long)offlineResetTime.count() && at <= (unsigned long)offlineResetTime.count() + 700);
}

// ============================================================================
// Hardware watchdog
// ============================================================================
static void watchdogReport(const char *what) {
    printf("  %-40s longest gap %3lu s of %lu s (ending %lu s after boot)\n", what, Watchdog.maxGap / 1000,
           Watchdog.timeoutMs / 1000, (Watchdog.maxGapEnd - g_bootStartMs) / 1000);
    CHECK(Watchdog.started && Watchdog.fired == 0 && Watchdog.maxGap < Watchdog.timeoutMs && Watchdog.misuse == 0);
}

// The watchdog starts first thing in setup(), and every long wait refreshes it
// often enough, with pessimistic blocking times: each publish 90 s, each sleep
// 2 minutes longer than asked (modem shutdown and start), failed gauge set-ups.
static void t_watchdog() {
    g_soc = 80;
    bootInit();
    Boot b = boot(RESET_REASON_POWER_DOWN, 0, [] {
        CHECK(Watchdog.started && Watchdog.startedAt == g_bootStartMs);
        CHECK(Watchdog.timeoutMs == (unsigned long)WATCHDOG_TIMEOUT.count());
        g_publishBlockMs = 90000;
        unsigned long w0 = g_ms;
        for (int i = 0; i < 200; i++) car(w0 + 1000 + i * 30000, 3, 30.0f, 0.0f);
        atDo(w0 + 1800000, [] { g_gauge.por = true; g_gauge.setupFailures = 50; });
        runFor(2 * 3600000UL);
        CHECK(g_published.size() >= 15);
        watchdogReport("normal mode, slow publishes, gauge set-up");
    });
    CHECK(b.kind == END_SCENARIO);
    // Recovery mode (the third crash), with a download running past the 30 minutes.
    for (int i = 0; i < 2; i++) boot(RESET_REASON_PANIC, 1, [] { runFor(1000); crashNow(); });
    b = boot(RESET_REASON_PANIC, 1, [] {
        CHECK(recoveryMode);
        g_publishBlockMs = 90000;
        atDo(g_ms + 25 * 60000, otaBegin);
        otaProgressEvery(g_ms + 25 * 60000, g_ms + 60 * 60000, 5000);
        runFor(39 * 60000);
        watchdogReport("recovery mode, long download");
    });
    CHECK(b.kind == END_SCENARIO);
    // A publish that never returns is a hang: the watchdog restarts the Boron.
    b = boot(RESET_REASON_POWER_DOWN, 0, [] { g_publishBlockMs = 9 * 60000; runFor(400000); CHECK(false); });
    CHECK(b.kind == RESTART_WATCHDOG);
    // Normal mode offline: the hourly modem restart (a sleep) refreshes it.
    b = boot(RESET_REASON_POWER_DOWN, 0, [] {
        g_connected = false; g_sleepOverheadMs = 120000;
        runFor(3 * 3600000UL);
        CHECK(g_sleeps >= 2);
        watchdogReport("normal mode offline (modem restarts)");
    });
    CHECK(b.kind == END_SCENARIO);
    // A stuck system thread: System.sleep() waits for it, so the hourly modem
    // restart doesn't return (modelled as a 9-minute sleep) and the watchdog fires.
    unsigned long s0 = g_ms;
    b = boot(RESET_REASON_POWER_DOWN, 0, [] { g_connected = false; g_sleepOverheadMs = 9 * 60000; runFor(2 * 3600000UL); CHECK(false); });
    CHECK(b.kind == RESTART_WATCHDOG && b.ms - s0 >= 3600000UL && b.ms - s0 <= 3600000UL + 10 * 60000UL);
    if (BENCH_FORCE_NORMAL) return;
    g_soc = 45;
    b = boot(RESET_REASON_POWER_DOWN, 0, [] {
        g_publishBlockMs = 90000; g_sleepOverheadMs = 120000;
        runFor(3 * 3600000UL);
        CHECK(g_sleeps >= 15);
        watchdogReport("low mode, slow publishes and sleeps");
    });
    CHECK(b.kind == END_SCENARIO);
    b = boot(RESET_REASON_POWER_DOWN, 0, [] {
        g_connected = false; g_sleepOverheadMs = 120000;
        runFor(3 * 3600000UL);
        watchdogReport("low mode offline (connect timeout, sleep)");
    });
    CHECK(b.kind == END_SCENARIO);
    b = boot(RESET_REASON_POWER_DOWN, 0, [] {
        g_publishBlockMs = 90000; g_sleepOverheadMs = 120000;
        CHECK(runUntil([] { return state == STATE_COLLECT; }, 200000));
        atDo(windowStartMs + 30000, otaBegin);
        otaProgressEvery(windowStartMs + 30000, windowStartMs + 3 * 3600000UL, 5000);
        runFor(2 * 3600000UL);
        watchdogReport("low mode, download capped each wake");
    });
    CHECK(b.kind == END_SCENARIO);
    b = boot(RESET_REASON_POWER_DOWN, 0, [] {
        g_publishBlockMs = 90000;
        CHECK(runUntil([] { return state == STATE_COLLECT; }, 200000));
        CHECK(callFunction("awake", "120") == 120);
        runFor(3 * 3600000UL);
        watchdogReport("awake for 2 h, then low mode");
    });
    CHECK(b.kind == END_SCENARIO);
}

// ============================================================================
// Solar 2S fuel gauge faults
// ============================================================================
// Set-up attempts must be at least CONFIG_RETRY_MS apart: a failed set-up
// blocks for ~3 s and the library throttles its own retries.
static void checkSetupSpacing() {
    const auto &a = g_gauge.setupAttempts;
    for (size_t i = 1; i < a.size(); i++) {
        if (a[i] - a[i - 1] < Solar2S::CONFIG_RETRY_MS) {
            printf("  FAIL: set-up attempts %zu and %zu only %lu ms apart\n", i - 1, i, a[i] - a[i - 1]);
            failures++;
        }
    }
}

// No gauge at all: low mode, battery reported as unknown, and the firmware
// doesn't keep calling begin().
static void t_gauge_absent() {
    g_soc = -1;
    setup();
    runFor(3600000);
    CHECK(powerMode == MODE_LOW);
    CHECK(g_sleeps >= 9);
    for (const auto &p : g_published) CHECK(num(p.data, "b") == -1 && num(p.data, "m") == 1);
    printf("  begin() %d times, update() %d times\n", g_gauge.beginCalls, g_gauge.updateCalls);
    CHECK(g_gauge.beginCalls == 1);
    CHECK(g_gauge.setupAttempts.empty());
}

// Gauge absent at boot, plugged in 20 minutes later (it needs set-up then):
// the firmware must find it without begin() being called again.
static void t_gauge_late() {
    g_soc = -1;
    setup();
    runFor(1200000);
    CHECK(powerMode == MODE_LOW);
    g_soc = 80; g_gauge.por = true;
    runFor(800000);
    CHECK(g_gauge.setupAttempts.size() == 1);
    CHECK(powerMode == MODE_NORMAL);
    CHECK(num(last(), "b") == 80 && num(last(), "m") == 0);
    CHECK(g_gauge.beginCalls == 1);
}

// Gauge set-up fails 4 times at boot, then succeeds: unknown battery (low mode)
// until it does, then back to normal mode.
static void t_gauge_setup_fails() {
    g_soc = 80; g_gauge.por = true; g_gauge.setupFailures = 4;
    setup();
    CHECK(powerMode == MODE_LOW);
    CHECK(runUntil([] { return powerMode == MODE_NORMAL; }, 3 * 3600000UL));
    printf("  normal mode after %lu s, %zu set-up attempts, begin() %d times\n",
           (g_ms - g_clockStart) / 1000, g_gauge.setupAttempts.size(), g_gauge.beginCalls);
    CHECK(g_gauge.setupAttempts.size() == 5);
    checkSetupSpacing();
    CHECK(g_gauge.beginCalls == 1);
    CHECK(!g_published.empty() && num(g_published[0].data, "b") == -1);
    size_t n = g_published.size();
    CHECK(waitPublishes(n + 1, 320000));
    CHECK(num(last(), "b") == 80 && num(last(), "m") == 0);
}

// Normal mode; 200 s into the window the gauge loses power and its set-up
// fails 15 times. Retries must respect CONFIG_RETRY_MS, the device protects
// the battery while it's unknown, and returns to normal mode once it's back.
static void t_gauge_reset() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    runTo(w0 + 200000);
    g_gauge.por = true; g_gauge.setupFailures = 15;
    CHECK(waitPublishes(1, 320000));
    CHECK(runUntil([] { return g_gauge.setupFailures == 0 && powerMode == MODE_NORMAL; }, 4 * 3600000UL));
    printf("  %zu set-up attempts, %d sleeps, begin() %d times\n", g_gauge.setupAttempts.size(), g_sleeps, g_gauge.beginCalls);
    checkSetupSpacing();
    CHECK(g_gauge.setupAttempts.size() == 16);
    CHECK(g_sleeps >= 1);                          // unknown battery: low mode meanwhile
    CHECK(g_gauge.beginCalls == 1);
    size_t n = g_published.size();
    CHECK(waitPublishes(n + 1, 320000));
    CHECK(num(last(), "b") == 80 && num(last(), "m") == 0 && num(last(), "w") == 300);
}

// Normal mode at 80 %; every second gauge read fails (a flaky I2C bus). One
// failed read must not switch the device to low mode.
static void t_gauge_flaky() {
    g_soc = 80; g_gauge.readFailEvery = 2;
    setup();
    runFor(3600000);
    printf("  %d of %d reads failed, %d sleeps, %zu publishes\n", g_gauge.failedUpdates, g_gauge.updateCalls, g_sleeps, g_published.size());
    CHECK(g_gauge.failedUpdates > 100);
    CHECK(g_sleeps == 0);
    CHECK(powerMode == MODE_NORMAL);
    CHECK(g_published.size() >= 11);
    for (const auto &p : g_published) CHECK(num(p.data, "m") == 0 && num(p.data, "w") == 300);
    CHECK(g_gauge.beginCalls == 1);
}

static void failOneReadOnWake() { g_gauge.readFailures = 1; }

// The 50/55 % hysteresis survives gauge dropouts, both ways.
static void t_gauge_hysteresis() {
    // Low mode, charged back to 52 %: a failed read at wake must not let the
    // next good read (still 52 %) switch to normal mode.
    g_soc = 45;
    setup();
    CHECK(waitPublishes(1, 80000));
    g_soc = 52;
    g_onWake = failOneReadOnWake;
    CHECK(waitPublishes(3, 2 * 400000));
    g_onWake = nullptr;
    CHECK(powerMode == MODE_LOW);
    for (const auto &p : g_published) CHECK(num(p.data, "m") == 1);
    g_soc = 56;
    CHECK(runUntil([] { return powerMode == MODE_NORMAL; }, 800000));

    // Normal mode, drained to 52 %: the gauge stops answering for 15 minutes
    // (unknown, so low mode), then answers again at 52 %: back to normal mode,
    // because 52 % is above the 50 % that would have switched it to low.
    g_soc = 52;
    runFor(330000);
    CHECK(powerMode == MODE_NORMAL);
    g_soc = -1;
    CHECK(runUntil([] { return powerMode == MODE_LOW; }, 330000));
    runFor(900000);
    CHECK(powerMode == MODE_LOW);
    g_soc = 52;
    CHECK(runUntil([] { return powerMode == MODE_NORMAL; }, 800000));

    // And from there a real drop below 50 % still means low mode.
    g_soc = 49;
    CHECK(runUntil([] { return powerMode == MODE_LOW; }, 330000));
    CHECK(g_gauge.beginCalls == 1);
}

// ============================================================================
// Radar input robustness
// ============================================================================
// The accepted line grammar, written independently of the firmware:
// ["unit",] [spaces] [+|-] digits with at most one '.', then end, ',', space or tab.
static bool oracle(const std::string &line, float &mph) {
    static const std::map<std::string, double> units = {
        {"mph", 1.0}, {"mps", 2.236936}, {"kmph", 0.621371}, {"kph", 0.621371}, {"fps", 0.681818}, {"cmps", 0.02236936}};
    size_t i = 0;
    double factor = 1.0;
    if (!line.empty() && line[0] == '"') {
        size_t close = line.find('"', 1);
        if (close == std::string::npos || close + 1 >= line.size() || line[close + 1] != ',') return false;
        auto u = units.find(line.substr(1, close - 1));
        if (u == units.end()) return false;
        factor = u->second;
        i = close + 2;
    }
    while (i < line.size() && line[i] == ' ') i++;
    size_t start = i;
    if (i < line.size() && (line[i] == '+' || line[i] == '-')) i++;
    int digits = 0, dots = 0;
    while (i < line.size() && (isdigit((unsigned char)line[i]) || line[i] == '.')) { (line[i] == '.' ? dots : digits)++; i++; }
    if (digits == 0 || dots > 1) return false;
    if (i < line.size() && line[i] != ',' && line[i] != ' ' && line[i] != '\t') return false;
    double v = strtod(line.substr(start, i - start).c_str(), nullptr) * factor;
    if (!(fabs(v) <= MAX_MPH)) return false;
    mph = (float)v;
    return true;
}

static void t_parse() {
    struct { const char *line; bool ok; float mph; } cases[] = {
        {"12.5", true, 12.5f}, {"-12.5", true, -12.5f}, {"+3", true, 3.0f}, {"0.7", true, 0.7f},
        {" 23.4", true, 23.4f}, {"23.4 ", true, 23.4f}, {"23.4,5.6", true, 23.4f}, {"499", true, 499.0f},
        {"\"mps\",-1.2", true, -2.6843f}, {"\"mph\",23.4", true, 23.4f}, {"\"cmps\",1500", true, 33.554f},
        {"-0", true, 0.0f}, {"-0.0", true, 0.0f}, {"0", true, 0.0f},
        {"12.3abc", false, 0}, {"12.3.4", false, 0}, {"abc", false, 0}, {"-", false, 0}, {".", false, 0},
        {"+", false, 0}, {"--5", false, 0}, {"nan", false, 0}, {"NaN", false, 0}, {"-nan", false, 0},
        {"inf", false, 0}, {"-inf", false, 0}, {"Infinity", false, 0}, {"1e30", false, 0}, {"1e3", false, 0},
        {"0x1A", false, 0}, {"99999", false, 0}, {"600", false, 0}, {"\"mps\",250", false, 0},
        {"\"mps\",1e9", false, 0}, {"\"mps\"", false, 0}, {"\"mps\",", false, 0}, {"\"mps\",abc", false, 0},
        {"\"m\"", false, 0}, {"\"m\",2.0", false, 0}, {"\"\",5", false, 0}, {"\"", false, 0},
        {"{\"speed\":12}", false, 0}, {"[30.5]", false, 0}, {"\"speed\",30", false, 0}, {"", false, 0},
    };
    for (const auto &c : cases) {
        float v = -12345;
        bool ok = parseSpeedLine(c.line, v);
        if (ok != c.ok || (ok && fabsf(v - c.mph) > 1e-3f)) {
            printf("  FAIL: \"%s\" -> %s %g, expected %s %g\n", c.line, ok ? "accepted" : "rejected", v, c.ok ? "accepted" : "rejected", c.mph);
            failures++;
        }
    }
    std::string digits(255, '7');                  // a full line buffer of digits: overflows a float
    float v;
    CHECK(!parseSpeedLine(digits.c_str(), v));

    // Fuzz against the independent grammar, fixed seed.
    std::mt19937 rng(20261204);
    const std::string alphabet = "0123456789012345678901234567890123456789...--+ ,,\"\"mpsmphkmfteEinaxXN{}[]:\t\x7f\x80\xff";
    int accepted = 0;
    for (int n = 0; n < 300000; n++) {
        std::string line;
        static const char *prefixes[] = {"\"mps\",", "\"mph\",", "\"m\",", "\"kmph\","};
        if (rng() % 4 == 0) line = prefixes[rng() % 4];
        size_t len = rng() % (n % 50 == 0 ? 300 : 12);
        for (size_t i = 0; i < len; i++) {
            char c = (rng() % 8 == 0) ? (char)(1 + rng() % 255) : alphabet[rng() % alphabet.size()];
            line += c;
        }
        float got = 0, want = 0;
        bool ok = parseSpeedLine(line.c_str(), got);
        bool wantOk = oracle(line, want);
        if (ok) accepted++;
        if (ok != wantOk || (ok && (!std::isfinite(got) || fabsf(got - want) > 1e-3f * std::max(1.0f, fabsf(want))))) {
            printf("  FAIL: fuzz line \"%s\": firmware %s %g, grammar %s %g\n", line.c_str(), ok ? "accepted" : "rejected", got, wantOk ? "accepted" : "rejected", want);
            if (++failures > 10) return;
        }
        if (ok && !(fabsf(got) <= MAX_MPH)) { printf("  FAIL: accepted %g mph\n", got); failures++; }
    }
    printf("  fuzz: %d of 300000 lines accepted\n", accepted);
}

// Random bytes at the radar's full rate (19200 baud = 1920 bytes/s).
static void torrent(std::mt19937 &rng, unsigned long fromMs, unsigned long ms, bool newlines) {
    for (unsigned long t = 0; t < ms; t += 10) {
        std::string chunk;
        for (int i = 0; i < 19; i++) {
            char c = (char)(rng() & 0xFF);
            if (!newlines && (c == '\n' || c == '\r')) c = 'x';
            chunk += c;
        }
        atRaw(fromMs + t, chunk);
    }
}
static void feedLines(unsigned long fromMs, int count, const std::string &line, const char *ending = "\r\n", unsigned long spacing = 150) {
    for (int i = 0; i < count; i++) atRaw(fromMs + i * spacing, line + ending);
}

static void t_radar_garbage() {
    g_soc = 80;
    setup();
    unsigned long w0 = g_ms;
    std::mt19937 rng(42);
    std::vector<int> real;
    auto realCar = [&](unsigned long ms, float mph) { car(ms, 5, mph, 0.0f); real.push_back((int)lroundf(fabsf(mph)) * (mph < 0 ? -1 : 1)); };

    torrent(rng, w0 + 1000, 60000, true);                         // 1-61 s: random bytes
    atRaw(w0 + 61500, "\r\n");
    realCar(w0 + 62000, 30.0f);                                   // A
    feedLines(w0 + 70000, 2, "33.3" + std::string(300, 'x'));      // longer than the line buffer
    feedLines(w0 + 70500, 3, std::string(300, '7'));               // 300 digits: overflows a float
    feedLines(w0 + 71000, 3, std::string(260, ' ') + "33.3");      // the reading falls past the buffer
    realCar(w0 + 73000, -25.0f);                                  // B
    feedLines(w0 + 80000, 3, std::string("\0\0\0", 3));            // NUL bytes
    feedLines(w0 + 80500, 4, std::string("12.3\0junk", 9));
    realCar(w0 + 83000, 27.0f);                                   // C, each line preceded by a NUL:
    for (int i = 0; i < 5; i++) atRaw(w0 + 83000 + i * 150 - 5, std::string("\0", 1));
    feedLines(w0 + 90000, 5, "31.0", "\n");                        // D: LF only
    real.push_back(31);
    feedLines(w0 + 93000, 5, "-32.0", "\r\r\n");                   // E: CR CR LF
    real.push_back(-32);
    feedLines(w0 + 96000, 5, "34.0", "\n\r");                      // F: LF CR
    real.push_back(34);
    feedLines(w0 + 99000, 5, "36.0", "\r");                        // CR only: lines run together, ignored
    atRaw(w0 + 100000, "\r\n");
    feedLines(w0 + 110000, 5, "12.3abc");                          // numbers with garbage
    feedLines(w0 + 112000, 5, "-41.5;");
    feedLines(w0 + 114000, 5, "1e30");                             // huge numbers
    feedLines(w0 + 116000, 5, "99999");
    feedLines(w0 + 118000, 5, "-1e39");
    feedLines(w0 + 120000, 5, "nan");                              // NaN / inf
    feedLines(w0 + 122000, 5, "inf");
    feedLines(w0 + 124000, 5, "-inf");
    feedLines(w0 + 126000, 5, "Infinity");
    feedLines(w0 + 128000, 5, "-0");                               // negative zero
    feedLines(w0 + 130000, 5, "-0.0");
    feedLines(w0 + 132000, 5, "{\"speed\":30.5,\"units\":\"mph\"}"); // JSON-ish
    feedLines(w0 + 134000, 5, "[30.5]");
    feedLines(w0 + 136000, 5, "{\"Product\":\"OPS243-C\"}");
    feedLines(w0 + 138000, 5, "\"mps\"");                          // unit lines without a number
    feedLines(w0 + 140000, 5, "\"m\"");
    feedLines(w0 + 142000, 5, "\"mps\",");
    feedLines(w0 + 144000, 5, "\"m\",12.0");
    {   // G: speed and distance lines interleaved, 70 ms apart (OPS243-C)
        const char *seq[] = {"\"m\",9.0", "\"mps\",13.0", "\"m\",8.5", "\"mps\",13.4", "\"m\",8.1", "\"mps\",13.2"};
        for (int i = 0; i < 6; i++) at(w0 + 150000 + i * 70, seq[i]);
        real.push_back(30);                                       // 13.4 m/s = 29.97 mph
    }
    torrent(rng, w0 + 160000, 20000, false);                      // 20 s with no line end at all
    atRaw(w0 + 180500, "\r\n");
    realCar(w0 + 181000, -45.0f);                                 // H
    torrent(rng, w0 + 190000, 30000, true);                       // more random bytes
    atRaw(w0 + 220500, "\r\n");
    realCar(w0 + 221000, 52.0f);                                  // I
    std::sort(real.begin(), real.end());

    CHECK(waitPublishes(1, 320000));
    show(g_published[0]);
    std::vector<int> got;
    for (auto &v : veh(last())) got.push_back((int)v.second);
    std::sort(got.begin(), got.end());
    printf("  real vehicles:");
    for (int r : real) printf(" %d", r);
    printf("\n  counted:      ");
    for (int r : got) printf(" %d", r);
    printf("\n");
    CHECK(got == real);
    CHECK(num(sect(last(), "in"), "n") + num(sect(last(), "out"), "n") == (long)real.size());
    CHECK(num(sect(last(), "in"), "max") == 52 && num(sect(last(), "out"), "max") == 45);
    CHECK(bufferIndex >= 0 && bufferIndex < LINE_BUFFER_SIZE);
}

// ============================================================================
// Event size limits
// ============================================================================
struct BatchSnap {
    DirectionStats s[2];
    VehicleRecord v[MAX_VEHICLE_LIST];
    uint16_t n;
    bool full;
    uint32_t q;
};
static BatchSnap snapBatch() {
    BatchSnap b;
    memcpy(b.s, stats, sizeof stats); memcpy(b.v, vehicleList, sizeof vehicleList);
    b.n = vehicleListCount; b.full = vehicleListFull; b.q = rejectedCount;
    return b;
}
static void restoreBatch(const BatchSnap &b) {
    memcpy(stats, b.s, sizeof stats); memcpy(vehicleList, b.v, sizeof vehicleList);
    vehicleListCount = b.n; vehicleListFull = b.full; rejectedCount = b.q;
}
static int lenWithVehicles() { return formatSurvey(nullptr, 0, true, true); }
static int lenWithHistograms() { return formatSurvey(nullptr, 0, true, false); }
static void addVehicleNow(int mph) {
    addReading((float)mph, g_ms); g_ms += 100;
    addReading((float)mph, g_ms); g_ms += 1900;
    closeOpenVehicle();
}
// Build a batch whose payload with the vehicle list is exactly L bytes.
static bool fillTo(int L) {
    static const int speeds[] = {-104, 103, -55, 46, -9, 8};
    rejectedCount = 0;
    while (L - lenWithVehicles() > 9) {
        bool added = false;
        for (int mph : speeds) {
            if (vehicleListCount >= MAX_VEHICLE_LIST) break;
            BatchSnap b = snapBatch();
            addVehicleNow(mph);
            if (lenWithVehicles() <= L) { added = true; break; }
            restoreBatch(b);
        }
        if (!added) break;
    }
    int extra = L - lenWithVehicles();              // pad with digits of "q"
    if (extra < 0 || extra > 9) { printf("  can't build a %d-byte batch (%d left)\n", L, extra); return false; }
    uint32_t q = 0;
    for (int i = 0; i < extra; i++) q = q ? q * 10 : 10;
    rejectedCount = q;
    return lenWithVehicles() == L;
}
static bool publishedTier(const char *expect, int limit) {
    const std::string &j = last();
    bool v = has(j, "veh"), h = has(j, "h");
    const char *tier = v ? "veh" : h ? "histogram" : "summary";
    printf("  limit %4d: %4zu B, %-9s %s\n", limit, j.size(), tier, j.size() > 160 ? (j.substr(0, 150) + "...").c_str() : j.c_str());
    return strcmp(tier, expect) == 0 && (int)j.size() <= limit && validJson(j) && vehicleListCompleteOrAbsent(j);
}

static void t_event_size() {
    g_soc = 80;
    setup();
    for (int L : {622, 782, 1024}) {
        g_maxEvent = L;
        restartWindowAt(g_ms + 1000);
        CHECK(fillTo(L));
        int vehicles = vehicleListCount;
        CHECK(publishSurvey());
        CHECK(last().size() == (size_t)L);
        CHECK(publishedTier("veh", L));             // exactly at the limit: the list is sent
        CHECK((int)veh(last()).size() == vehicles);

        rejectedCount = rejectedCount ? rejectedCount * 10 : 10;
        CHECK(lenWithVehicles() == L + 1);
        CHECK(publishSurvey());
        CHECK(publishedTier("histogram", L));       // one byte over: histograms, no list

        // Histograms always fit in 622 bytes (see t_event_worst), so a lower
        // limit stands in for "even histograms don't fit".
        g_maxEvent = lenWithHistograms() - 1;
        CHECK(publishSurvey());
        CHECK(publishedTier("summary", g_maxEvent));
        g_maxEvent = lenWithHistograms();
        CHECK(publishSurvey());
        CHECK(publishedTier("histogram", g_maxEvent));
    }

    // A device limit above the firmware's 1024-byte buffer is capped to the buffer.
    g_maxEvent = 4096;
    restartWindowAt(g_ms + 1000);
    CHECK(fillTo(1025));
    CHECK(publishSurvey());
    CHECK(publishedTier("histogram", 1024));
    restartWindowAt(g_ms + 1000);
    CHECK(fillTo(1024));
    CHECK(publishSurvey());
    CHECK(publishedTier("veh", 1024));

    // More vehicles than the list holds: no list, even though 96 short entries would fit.
    g_maxEvent = 1024;
    restartWindowAt(g_ms + 1000);
    for (int i = 0; i <= MAX_VEHICLE_LIST; i++) { addReading(6.0f, g_ms); addReading(6.0f, g_ms + 10); g_ms += 1010; closeOpenVehicle(); }
    CHECK(vehicleListFull && vehicleListCount == MAX_VEHICLE_LIST);
    CHECK(formatSurvey(nullptr, 0, true, true) < 1024 - 600);   // the list isn't in it at all
    CHECK(publishSurvey());
    CHECK(publishedTier("histogram", 1024));

    // Through the state machine: a window whose payload with the list is just over the limit.
    g_maxEvent = 622;
    restartWindowAt(g_ms + 1000);
    unsigned long w0 = g_ms;
    for (int i = 0; i < 60; i++) car(w0 + 1000 + i * 4000, 3, (i % 2 ? -1 : 1) * (100.0f + i), 0.0f);
    size_t n = g_published.size();
    CHECK(waitPublishes(n + 1, 320000));
    CHECK(publishedTier("histogram", 622));
}

// Worst case for the histogram form: every field at its widest.
static void t_event_worst() {
    g_soc = 80;
    setup();
    for (auto &s : stats) {
        for (auto &b : s.bins) b = 0xFFFF;
        s.count = 0xFFFFFFFFu;
        s.maxMph = MAX_MPH;
    }
    rejectedCount = 0xFFFFFFFFu;
    batchStartUnix = 4102444800;                   // 2100-01-01: 10 digits
    listenedMs = 0xFFFFFFFFu;                      // the Boron's unsigned long maximum
    batterySocPct = 100; batteryPackMv = 8400; powerMode = MODE_LOW;
    vehicleListFull = true;                        // that many vehicles never fit the list
    int len = lenWithHistograms();
    char b[MAX_EVENT_BUFFER + 1];
    formatSurvey(b, sizeof b, true, false);
    printf("  worst case with histograms: %d B: %s\n", len, b);
    // p50 and p85 print as one digit here (with n this large, count * pct
    // overflows; a real batch can't reach 50 million vehicles), so allow
    // 2 more digits for each of the four.
    CHECK(len + 8 <= 500);                         // docs/payload_format.md: "under 500 bytes"
    CHECK(validJson(b));
    for (int L : {622, 782, 1024}) {
        g_maxEvent = L;
        CHECK(publishSurvey());
        CHECK(publishedTier("histogram", L));
    }
}

// ============================================================================
struct TestCase {
    const char *name;
    void (*fn)();
    bool powerModes;   // needs battery-driven power modes (skipped in a BENCH_MODE build)
    bool wrapVariants; // also run with millis() starting just below the wrap
};
static const TestCase TESTS[] = {
    {"normal", t_normal, false, true},
    {"survey", t_survey, false, true},
    {"heavy", t_heavy, false, true},
    {"smalllimit", t_small_limit, false, true},
    {"fail", t_publish_fail, false, true},
    {"offline", t_offline_then_online, false, true},
    {"low", t_low_mode, true, true},
    {"nogauge", t_no_gauge, true, true},
    {"grouping", t_grouping, false, true},
    {"overrun", t_overrun, true, true},
    {"led", t_led, false, true},
    {"units", t_units, false, true},
    {"vehicles", t_vehicles, false, true},
    {"samet", t_same_t, false, true},
    {"longoffline", t_long_offline, false, true},
    {"wrapvehicle", t_wrap_vehicle, false, false},
    {"wrapwindow", t_wrap_window, false, false},
    {"wrapcap", t_wrap_overrun_cap, false, false},
    {"lowoffline", t_low_offline, true, true},
    {"fwupdate", t_firmware_update_wait, true, true},
    {"otalow", t_ota_low, true, true},
    {"otacap", t_ota_cap, true, true},
    {"resethold", t_reset_hold, false, true},
    {"resetdefer", t_reset_defer, false, true},
    {"resetlimit", t_reset_limit, false, true},
    {"resetholdlow", t_reset_hold_low, true, true},
    {"resetnotupdate", t_reset_not_update, false, true},
    {"updatehold", t_update_hold, true, false},
    {"updateholddl", t_update_hold_download, true, true},
    {"updatepending", t_update_pending_wait, true, true},
    {"awake", t_awake, true, true},
    {"status", t_status, false, true},
    {"statuslow", t_status_low, true, true},
    {"crashloop", t_crash_loop, false, true},
    {"crashtwice", t_crash_twice, false, true},
    {"crashclear", t_crash_clear, false, true},
    {"offlinemodem", t_offline_modem, false, true},
    {"lipo", t_lipo, false, true},
    {"sleepnet", t_sleep_network, true, true},
    {"offlinereset", t_offline_reset, false, false},
    {"watchdog", t_watchdog, false, false},
    {"gaugeabsent", t_gauge_absent, true, true},
    {"gaugelate", t_gauge_late, true, true},
    {"gaugesetup", t_gauge_setup_fails, true, true},
    {"gaugereset", t_gauge_reset, true, true},
    {"gaugeflaky", t_gauge_flaky, true, true},
    {"gaugehyst", t_gauge_hysteresis, true, true},
    {"parse", t_parse, false, false},
    {"radargarbage", t_radar_garbage, false, true},
    {"eventsize", t_event_size, false, true},
    {"eventworst", t_event_worst, false, false},
};
// Wrap variants that a full run adds: millis() starts this many ms before it
// wraps, so the wrap falls in setup, the first window, its end, the publish,
// the low-mode sleep, the next wake, and so on.
static const unsigned long WRAP_STARTS_MS[] = {1000, 4000, 8000, 30000, 63500, 66000, 150000,
                                               299990, 306000, 310000, 365000, 372000, 610000};

static int verbosity = 0;

// Runs one test in a child process; returns 0 = passed, 1 = failed, 2 = skipped.
static int runOne(const TestCase &t, bool atWrap, unsigned long beforeWrapMs) {
    char label[96];
    if (atWrap) snprintf(label, sizeof label, "%s@%lu", t.name, beforeWrapMs);
    else snprintf(label, sizeof label, "%s", t.name);
    if (BENCH_FORCE_NORMAL && t.powerModes) {
        printf("skip  %s (BENCH_MODE forces normal mode)\n", label);
        return 2;
    }
    fflush(stdout);
    int fd[2];
    if (pipe(fd) != 0) { perror("pipe"); exit(2); }
    pid_t pid = fork();
    if (pid < 0) { perror("fork"); exit(2); }
    if (pid == 0) {
        close(fd[0]);
        dup2(fd[1], 1); dup2(fd[1], 2); close(fd[1]);
        g_verbose = verbosity >= 2;
        if (atWrap) startClockBeforeWrap(beforeWrapMs);
        t.fn();
        checkAllPublishes();
        printf(failures ? "  %d FAILED\n" : "  ok\n", failures);
        fflush(stdout);
        _exit(failures ? 1 : 0);
    }
    close(fd[1]);
    std::string out;
    char buf[4096];
    ssize_t n;
    while ((n = read(fd[0], buf, sizeof buf)) > 0) out.append(buf, (size_t)n);
    close(fd[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    bool passed = WIFEXITED(status) && WEXITSTATUS(status) == 0;
    printf("%s  %s", passed ? "ok  " : "FAIL", label);
    if (WIFSIGNALED(status)) printf(" (crashed: signal %d)", WTERMSIG(status));
    printf("\n");
    if (!passed || verbosity >= 1) fputs(out.c_str(), stdout);
    return passed ? 0 : 1;
}

int main(int argc, char **argv) {
    std::vector<std::string> names;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "-v") verbosity = 1;
        else if (a == "-vv") verbosity = 2;
        else if (a == "--list") {
            for (const auto &t : TESTS) printf("%s\n", t.name);
            return 0;
        }
        else names.push_back(a);
    }
    int counts[3] = {0, 0, 0};
    if (names.empty() || names == std::vector<std::string>{"all"} || names == std::vector<std::string>{"sweep"}) {
        bool sweep = !names.empty() && names[0] == "sweep";
        for (const auto &t : TESTS) counts[runOne(t, false, 0)]++;
        std::vector<unsigned long> starts(std::begin(WRAP_STARTS_MS), std::end(WRAP_STARTS_MS));
        if (sweep) {                               // every 3.7 s from 0.5 s to 12 min before the wrap
            starts.clear();
            for (unsigned long ms = 500; ms < 720000; ms += 3700) starts.push_back(ms);
        }
        for (const auto &t : TESTS) {
            if (!t.wrapVariants || (sweep && strcmp(t.name, "longoffline") == 0)) continue;
            for (unsigned long ms : starts) counts[runOne(t, true, ms)]++;
        }
    }
    else {
        for (const auto &spec : names) {
            std::string name = spec;
            bool atWrap = false;
            unsigned long ms = 0;
            size_t p = spec.find('@');
            if (p != std::string::npos) { name = spec.substr(0, p); atWrap = true; ms = strtoul(spec.c_str() + p + 1, nullptr, 10); }
            const TestCase *found = nullptr;
            for (const auto &t : TESTS) if (name == t.name) found = &t;
            if (!found) { printf("unknown test %s (--list shows them)\n", name.c_str()); return 2; }
            counts[runOne(*found, atWrap, ms)]++;
        }
    }
    printf("%d passed, %d failed, %d skipped (BENCH_MODE=%d)\n", counts[0], counts[1], counts[2], (int)BENCH_MODE);
    return counts[1] ? 1 : 0;
}
