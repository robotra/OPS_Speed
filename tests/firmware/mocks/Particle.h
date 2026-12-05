// Host-side stand-in for the parts of Device OS that OPS_Particle.cpp uses.
// The test program defines the g_* variables and sets them to drive a scenario.
#pragma once
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <deque>
#include <map>
#include <new>
#include <string>
#include <vector>
#include <time.h>

using namespace std::chrono_literals;

// ---- clock -----------------------------------------------------------------
// millis() is g_ms. It is an unsigned long like on the Boron, but 64 bits wide
// on a 64-bit host, so the wraparound tests start it just below 2^64 instead of
// 2^32. The firmware keeps millis() values in unsigned long throughout, so the
// arithmetic is the same; see tests/firmware/README.md.
extern unsigned long g_ms;
extern unsigned long g_clockStart;  // g_ms when the test started
extern bool g_timeValid;
extern time_t g_unixBase;           // unix time at g_ms == g_clockStart
inline unsigned long millis() { return g_ms; }
inline void mockWatchdogCheck();    // below: fires the watchdog if it ran out
inline void delay(unsigned long ms) { g_ms += ms; mockWatchdogCheck(); }
#define waitFor(fn, ms) (void)0

// ---- reset hook ----------------------------------------------------------------
// Everything that restarts the Boron (System.reset(), an update
// restart, the watchdog) ends in mockRestart(). With g_restartHook unset it is
// only recorded, and the firmware carries on (the test checks what it did next);
// the boot simulator in test_fw.cpp sets the hook to end the simulated boot.
enum RestartKind { RESTART_USER = 1, RESTART_UPDATE = 3, RESTART_WATCHDOG };
struct RestartRecord { int kind; uint32_t data; unsigned long ms; };
extern std::vector<RestartRecord> g_restarts;
extern void (*g_restartHook)(int kind, uint32_t data);
inline void mockRestart(int kind, uint32_t data) {
    g_restarts.push_back({kind, data, g_ms});
    if (g_restartHook) g_restartHook(kind, data);
}

// ---- strings, version, retained memory -------------------------------------------
struct String {
    std::string s;
    String(const char *c = "") : s(c) {}
    const char *c_str() const { return s.c_str(); }
};
// Device OS stores it in the module info; here, just check it fits a uint16_t.
#define PRODUCT_VERSION(x) static_assert((x) >= 1 && (x) <= 65535, "PRODUCT_VERSION must be 1-65535")
// Device OS puts retained variables in their own RAM section that survives a
// reset. Here they go in a section the boot simulator copies from one simulated
// boot to the next (__start_/__stop_retained_user).
#define retained __attribute__((section("retained_user")))

// ---- pins --------------------------------------------------------------------
enum { D0 = 0, D1, D2, D3, D4, D5, D6, D7, D8, D9, D10 };
#define OUTPUT 1
#define HIGH 1
#define LOW 0
extern int g_pin[32];
inline void pinMode(int, int) {}
inline void digitalWrite(int p, int v) { g_pin[p] = v; }

// ---- logging -----------------------------------------------------------------
#define SYSTEM_MODE(x)
#define LOG_LEVEL_INFO 1
struct SerialLogHandler { SerialLogHandler(int) {} };
extern bool g_verbose;
struct FakeLog {
    void out(const char *lvl, const char *fmt, va_list a) {
        if (!g_verbose) return;
        printf("  [%7lu %s] ", g_ms - g_clockStart, lvl); vprintf(fmt, a); printf("\n");
    }
    [[gnu::format(printf, 2, 3)]] void info(const char *f, ...) { va_list a; va_start(a, f); out("info", f, a); va_end(a); }
    [[gnu::format(printf, 2, 3)]] void warn(const char *f, ...) { va_list a; va_start(a, f); out("warn", f, a); va_end(a); }
    [[gnu::format(printf, 2, 3)]] void error(const char *f, ...) { va_list a; va_start(a, f); out("ERR ", f, a); va_end(a); }
};
extern FakeLog Log;

// ---- serial ------------------------------------------------------------------
struct FakeUsb { void begin(long) {} static bool isConnected() { return true; } int available() { return 0; } int read() { return -1; } };
extern FakeUsb Serial;
struct FakeUart {
    std::deque<char> rx;
    long baud = 0;
    void begin(long b) { baud = b; }
    void end() {}
    int available() { return (int)rx.size(); }
    int read() { if (rx.empty()) return -1; char c = rx.front(); rx.pop_front(); return (unsigned char)c; }
    std::vector<std::string> sent;
    void print(const char *s) { sent.push_back(s); }
    size_t write(uint8_t) { return 1; }
    void flush() {}
    void feed(const std::string &s) { for (char c : s) rx.push_back(c); }
};
extern FakeUart Serial1;

struct hal_usart_buffer_config_t {
    uint16_t size;
    void *rx_buffer;
    size_t rx_buffer_size;
    void *tx_buffer;
    size_t tx_buffer_size;
};

// ---- time ----------------------------------------------------------------------
struct FakeTime {
    bool isValid() { return g_timeValid; }
    time_t now() { return g_unixBase + (time_t)((g_ms - g_clockStart) / 1000); }
};
extern FakeTime Time;

// ---- cloud -----------------------------------------------------------------------
enum PublishFlag { PRIVATE };
struct Published { std::string name, data; unsigned long ms; };
extern std::vector<Published> g_published;
extern std::vector<Published> g_failedPublishes;   // attempts that returned false
extern std::vector<Published> g_oversize;          // attempts longer than maxEventDataSize()
extern bool g_connected;
extern int g_failPublishAt;        // index of the publish to fail, -1 = never
extern int g_publishAttempts;
extern int g_maxEvent;
extern unsigned long g_publishBlockMs;             // how long each publish blocks
// Events other than speed_survey (ops_status) are kept apart, so the survey
// tests' publish counts and g_failPublishAt indexes don't change.
extern std::vector<Published> g_otherEvents;
extern std::vector<Published> g_otherFailed;
extern int g_failOtherPublishes;                   // fail the next N of them
typedef int (*CloudFunction)(String);
extern std::map<std::string, CloudFunction> g_functions;
extern bool g_connectCalled;
extern int g_connectCalls;
extern bool g_functionAfterConnect;                // registered after Particle.connect()
struct FakeParticle {
    void connect() { g_connectCalled = true; g_connectCalls++; }
    bool connected() { return g_connected; }
    bool function(const char *name, CloudFunction fn) {
        if (g_connectCalled) g_functionAfterConnect = true;
        g_functions[name] = fn;
        return true;
    }
    bool publish(const char *name, const char *data, PublishFlag) {
        g_ms += g_publishBlockMs;
        mockWatchdogCheck();
        if (strcmp(name, "speed_survey") != 0) {
            if (g_failOtherPublishes > 0 || strlen(data) > (size_t)g_maxEvent) {
                if (g_failOtherPublishes > 0) g_failOtherPublishes--;
                g_otherFailed.push_back({name, data, g_ms});
                return false;
            }
            g_otherEvents.push_back({name, data, g_ms});
            return true;
        }
        int idx = g_publishAttempts++;
        if (strlen(data) > (size_t)g_maxEvent) {
            // Device OS refuses event data over the limit.
            g_oversize.push_back({name, data, g_ms});
            g_failedPublishes.push_back({name, data, g_ms});
            return false;
        }
        if (idx == g_failPublishAt) { g_failedPublishes.push_back({name, data, g_ms}); return false; }
        g_published.push_back({name, data, g_ms});
        return true;
    }
    int maxEventDataSize() { return g_maxEvent; }
};
extern FakeParticle Particle;
struct FakeCellular { void on() {} };
extern FakeCellular Cellular;

// ---- system / sleep ----------------------------------------------------------------
typedef int system_event_t;
enum : int { firmware_update = 1 << 8 };
enum : unsigned { firmware_update_begin = 0, firmware_update_complete = 1, firmware_update_progress = 2,
                  firmware_update_failed = (unsigned)-1 };
enum {
    RESET_REASON_NONE = 0, RESET_REASON_UNKNOWN = 10, RESET_REASON_PIN_RESET = 20,
    RESET_REASON_POWER_MANAGEMENT = 30, RESET_REASON_POWER_DOWN = 40, RESET_REASON_POWER_BROWNOUT = 50,
    RESET_REASON_WATCHDOG = 60, RESET_REASON_UPDATE = 70, RESET_REASON_UPDATE_TIMEOUT = 90,
    RESET_REASON_SAFE_MODE = 110, RESET_REASON_PANIC = 130, RESET_REASON_USER = 140
};
enum HAL_Feature { FEATURE_RESET_INFO = 1 };
struct SystemResetFlags { uint32_t v = 0; SystemResetFlags() {} explicit SystemResetFlags(uint32_t x) : v(x) {} };
const SystemResetFlags RESET_NO_WAIT(1);
enum class SystemSleepMode { ULTRA_LOW_POWER };
const int NETWORK_INTERFACE_CELLULAR = 2;
struct SystemSleepConfiguration {
    std::chrono::milliseconds dur{0};
    bool keepNetwork = false;             // network standby: modem stays registered
    SystemSleepConfiguration &mode(SystemSleepMode) { return *this; }
    SystemSleepConfiguration &duration(std::chrono::milliseconds d) { dur = d; return *this; }
    SystemSleepConfiguration &network(int iface, int flags = 0) { (void)flags; keepNetwork = iface == NETWORK_INTERFACE_CELLULAR; return *this; }
};
// The Boron's own LiPo and its fuel gauge (MAX17043).
enum { BATTERY_STATE_UNKNOWN = 0, BATTERY_STATE_NOT_CHARGING, BATTERY_STATE_CHARGING,
       BATTERY_STATE_CHARGED, BATTERY_STATE_DISCHARGING, BATTERY_STATE_FAULT, BATTERY_STATE_DISCONNECTED };
extern int g_lipoState;
extern float g_lipoV;                 // what getVCell() returns (-1 = gauge error)
struct FuelGauge {
    float getVCell() { return g_lipoV; }
};
extern std::vector<bool> g_sleepKeptNetwork;   // per sleep: was the modem kept on?
extern int g_sleeps;
extern int g_radarPinWhenSleeping;
extern unsigned long g_lastSleepAt;   // millis() when the last sleep started
extern unsigned long g_sleepOverheadMs;   // extra time a sleep takes (modem off and on)
extern float g_soc;
extern float g_socOnWake;    // < -1 = unchanged
extern void (*g_onWake)();   // called after each sleep, if set
// Device OS state the tests set and read.
extern int g_resetReason;
extern uint32_t g_resetReasonData;
extern bool g_featureResetInfo;
extern bool g_updatesEnabled;
extern bool g_updatesPending;         // the cloud has an update waiting (updates were off)
extern bool g_updatesForced;
extern int g_disableUpdatesOffline;   // System.disableUpdates() calls while not connected
extern std::vector<std::pair<unsigned long, bool>> g_updateFlagChanges;   // (ms, enabled)
extern bool g_resetEnabled;
extern bool g_resetPending;
extern bool g_otaRunning;             // a download is in progress
extern void (*g_sysHandler)(system_event_t, int);
extern int g_sysHandlerEvents;
struct FakeSystem {
    void on(int events, void (*h)(system_event_t, int)) { g_sysHandler = h; g_sysHandlerEvents = events; }
    int batteryState() { return g_lipoState; }
    void sleep(const SystemSleepConfiguration &c) {
        g_sleeps++;
        g_sleepKeptNetwork.push_back(c.keepNetwork);
        g_radarPinWhenSleeping = g_pin[D2];
        g_lastSleepAt = g_ms;
        // Device OS cancels a download before sleeping (system_sleep.cpp).
        if (g_otaRunning) { g_otaRunning = false; if (g_sysHandler) g_sysHandler(firmware_update, (int)firmware_update_failed); }
        g_ms += (unsigned long)c.dur.count() + g_sleepOverheadMs;
        mockWatchdogCheck();
        if (g_socOnWake > -1.5f) { g_soc = g_socOnWake; g_socOnWake = -2; }
        if (g_onWake) g_onWake();
    }
    String version() { return String("6.4.1"); }
    bool featureEnabled(HAL_Feature) { return g_featureResetInfo; }
    int enableFeature(HAL_Feature) { g_featureResetInfo = true; return 0; }
    int resetReason() { return g_featureResetInfo ? g_resetReason : RESET_REASON_NONE; }
    uint32_t resetReasonData() { return g_featureResetInfo ? g_resetReasonData : 0; }
    void enableUpdates() { if (!g_updatesEnabled) g_updateFlagChanges.push_back({g_ms, true}); g_updatesEnabled = true; }
    void disableUpdates() {
        if (!g_connected) g_disableUpdatesOffline++;
        if (g_updatesEnabled) g_updateFlagChanges.push_back({g_ms, false});
        g_updatesEnabled = false;
    }
    uint8_t updatesEnabled() { return g_updatesEnabled; }
    uint8_t updatesPending() { return g_updatesPending; }
    uint8_t updatesForced() { return g_updatesForced; }
    void disableReset() { g_resetEnabled = false; }
    // With a reset pending, enabling resets restarts the Boron.
    void enableReset() { g_resetEnabled = true; process(); }
    // The system thread restarts the Boron when a reset is pending and allowed
    // (system_shutdown_if_needed()). The test calls it every tick.
    void process() { if (g_resetPending && g_resetEnabled) { g_resetPending = false; mockRestart(RESTART_UPDATE, 0); } }
    uint8_t resetPending() { return g_resetPending; }
    void reset() { mockRestart(RESTART_USER, 0); }
    void reset(uint32_t data, SystemResetFlags = SystemResetFlags()) { mockRestart(RESTART_USER, data); }
};
extern FakeSystem System;

// ---- hardware watchdog ---------------------------------------------------------------
// Counts while the Boron sleeps (SLEEP_RUNNING, the Boron default). Checked
// whenever the mock lets time pass, so a blocking call that runs past the
// timeout fires it there.
struct WatchdogConfiguration {
    unsigned long ms = 5000;
    WatchdogConfiguration &timeout(std::chrono::milliseconds t) { ms = (unsigned long)t.count(); return *this; }
};
struct FakeWatchdog {
    bool initialised = false, started = false;
    unsigned long timeoutMs = 0, startedAt = 0, last = 0, maxGap = 0, maxGapEnd = 0;
    int fired = 0, misuse = 0, refreshes = 0;
    int init(const WatchdogConfiguration &c) { if (started) { misuse++; return -1; } timeoutMs = c.ms; initialised = true; return 0; }
    int start() { if (!initialised) { misuse++; return -1; } if (!started) { started = true; startedAt = last = g_ms; } return 0; }
    int refresh() { check(); last = g_ms; refreshes++; return 0; }
    void check() {
        if (!started) return;
        unsigned long gap = g_ms - last;
        if (gap > maxGap) { maxGap = gap; maxGapEnd = g_ms; }
        if (gap >= timeoutMs) { fired++; last = g_ms; mockRestart(RESTART_WATCHDOG, 0); }
    }
};
extern FakeWatchdog Watchdog;
inline void mockWatchdogCheck() { Watchdog.check(); }

// ---- RGB LED -------------------------------------------------------------------
struct FakeRGB {
    bool ctl = false; int r = -1, g = -1, b = -1;
    void control(bool on) { ctl = on; if (!on) { r = g = b = -1; } }
    bool controlled() { return ctl; }
    void color(int rr, int gg, int bb) { r = rr; g = gg; b = bb; }
};
extern FakeRGB RGB;
