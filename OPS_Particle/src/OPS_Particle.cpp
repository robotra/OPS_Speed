// Particle Boron - OmniPreSense OPS243 traffic speed survey, powered by a Solar 2S board
//
// The OPS243 sends speed readings over Serial1 (D10 = RX, D9 = TX). Consecutive
// readings are grouped into vehicles, and each vehicle's peak speed goes into a
// per-direction speed distribution. Every listening window publishes one fixed-size
// summary event: counts, median, 85th percentile, top speed and a 5 mph histogram.
// The size doesn't grow with traffic. The format is in docs/payload_format.md.
//
// Power policy, driven by the Solar 2S fuel gauge (MAX17261 on D0/D1):
//   Normal mode (battery >= 50 %): radar always on, publish every 5 min.
//   Low mode    (battery <  50 %): 1:6 duty cycle. Wake, connect, power the radar,
//                                  listen for 1 min, publish, radar off, sleep 5 min.
//   Low mode ends when the battery is back to 55 % (hysteresis, so it doesn't flap).
//   If the gauge can't be read (3 failed reads in a row), the firmware uses low mode
//   to protect the battery. A single failed read doesn't change the mode.
//
// Remote firmware updates (docs/ota.md):
//   - A hardware watchdog resets the Boron if loop() stops running.
//   - 3 crashes or watchdog resets in a row, with no healthy run between them, start
//     recovery mode: radar off, online for 30 min waiting for a fixed firmware.
//   - Without the cloud, normal mode restarts the modem every hour, and the Boron
//     restarts once after 24 hours.
//   - The restart that applies an update waits until the current batch is published.
//   - Low mode stays awake while an update downloads (up to 10 min per wake).
//   - An "ops_status" event at each boot reports FIRMWARE_VERSION and the reset reason.
//   - The "awake" cloud function keeps the Boron awake for up to 2 hours.

#include "Particle.h"
#include "Solar2S.h"
#include <math.h>
#include <new>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// System threading is always on in Device OS 6.2+, so SYSTEM_THREAD(ENABLED) isn't needed.
SYSTEM_MODE(SEMI_AUTOMATIC);

// Firmware version. Raise it by one for every build that goes to a device. The
// ops_status event reports it, and product firmware uploaded to the Particle
// Console must carry the same number (1-65535). It starts at 3 because the two
// earlier builds (speed_v1, then speed_survey v2) didn't set a version.
#define FIRMWARE_VERSION 3
PRODUCT_VERSION(FIRMWARE_VERSION);

SerialLogHandler logHandler(LOG_LEVEL_INFO);

// ---- Hardware --------------------------------------------------------------
// Boron pin driving a high-side load switch in the OPS243's supply (J3 pin 9).
// HIGH = radar powered. Without a switch the radar keeps drawing ~1.5 W while
// the Boron sleeps. Set this to -1 if the radar is wired straight to the supply.
const int RADAR_POWER_PIN = D2;
// The OPS243 starts within 2 s of power-up and streams 300 ms later (datasheet).
const unsigned long RADAR_BOOT_MS = 2500;

// Capacity of one series group of the pack, which is what the fuel gauge counts.
// Pack: 2S2P EVE INR18650-35V, 3500 mAh per cell, so two in parallel = 7000 mAh.
const uint16_t CELL_CAPACITY_MAH = 7000;

#define SENSOR_BAUD_PRIMARY 19200
#define SENSOR_BAUD_FALLBACK 9600
#define LINE_BUFFER_SIZE 256

// ---- Bench testing ---------------------------------------------------------
// BENCH_FORCE_NORMAL: always use normal mode (radar on, no sleep), even with no
//   Solar 2S connected.
// LOG_RAW_LINES: log every line the radar sends, and a byte count every 10 s.
// USB_PASSTHROUGH: bytes typed into the Boron's USB serial port are forwarded to
//   the radar, so its API can be used from a PC terminal (replies are logged).
//   OPS243 commands are two characters, sent with no line ending (e.g. ??).
// All three are on while BENCH_MODE is 1. Off by default (field build); for a
// bench build, set it to 1 here or compile with -DBENCH_MODE=1.
#ifndef BENCH_MODE
#define BENCH_MODE 0
#endif
const bool BENCH_FORCE_NORMAL = BENCH_MODE;
const bool LOG_RAW_LINES = BENCH_MODE;
const bool USB_PASSTHROUGH = BENCH_MODE;

// ---- Radar settings --------------------------------------------------------
// Sent to the radar each time it powers up (it forgets settings when powered off).
// "US" = report speed in mph (AN-010). The firmware converts from any speed unit
// anyway, and ignores the distance lines ("m",2.0) the OPS243-C also sends.
const char *RADAR_SETUP_COMMANDS[] = { "US" };
// Which sign means "coming towards the sensor". Flip if the LED shows blue
// for vehicles approaching.
const bool INVERT_DIRECTION = false;

// ---- Power policy ----------------------------------------------------------
const float LOW_POWER_ENTER_PCT = 50.0f;
const float LOW_POWER_EXIT_PCT = 55.0f;

const std::chrono::milliseconds connectMaxTime = 6min;
const std::chrono::milliseconds normalWindow = 5min;      // normal mode: publish interval
const std::chrono::milliseconds lowWindow = 1min;         // low mode: listening time per wake
constexpr std::chrono::seconds lowSleepTime = 5min;       // low mode: sleep between wakes
// Below 15 minutes the modem stays on during the sleep (network standby): Particle
// says never to turn it off for sleeps under 10 minutes, and from 10 to 15 it's a
// toss-up. Above 15, turning it off uses the least power.
constexpr bool LOW_SLEEP_KEEPS_NETWORK = lowSleepTime < std::chrono::minutes(15);
const unsigned long BATTERY_CHECK_MS = 10000;             // normal mode: gauge read interval
// Failed gauge reads in a row before the battery counts as unknown (low mode).
// Fewer keep the current mode, so an I2C glitch doesn't send the Boron to sleep.
const uint8_t BATTERY_FAILS_UNKNOWN = 3;

// ---- Vehicle detection -----------------------------------------------------
// Readings less than VEHICLE_GAP_MS apart, in the same direction, are one vehicle.
const unsigned long VEHICLE_GAP_MS = 1000;
const float MIN_READING_MPH = 0.5f;                       // ignore readings below this
// Readings above this can only come from corrupt lines (the OPS243 is specified
// to about 138 mph), so they are ignored.
const float MAX_READING_MPH = 500.0f;
const unsigned long WINDOW_OVERRUN_MS = 10000;            // max wait for a vehicle still in view at window end
// A detection counts as a vehicle in the survey only if it has at least
// MIN_READS readings and a peak of at least MIN_VEHICLE_MPH. Others (noise,
// pedestrians) are counted in "q". Runners and cyclists above this speed are
// counted as vehicles: aim the radar to keep a trail out of its beam.
const uint16_t MIN_READS = 2;
const float MIN_VEHICLE_MPH = 5.0f;

// ---- Speed survey ----------------------------------------------------------
#define MAX_TRACK_MPH 127                                 // speeds above this go in the top bin
#define HIST_BIN_MPH 5                                    // published histogram bin width
#define HIST_BINS 17                                      // 0-4, 5-9, ... 75-79, 80+
// Individual vehicles are also sent ("veh") whenever the list fits in the event.
// On a busy road it doesn't, and the event carries the summary only.
#define MAX_VEHICLE_LIST 96

// ---- Status LED ------------------------------------------------------------
// While a vehicle is in view, the Boron's RGB LED shows its direction, using the
// same colours as the OPS243's own LED: red = coming towards the sensor (positive
// speed), blue = going away (negative speed). Between vehicles the LED goes back
// to showing the cloud connection status.
const bool SHOW_DIRECTION_ON_LED = true;
const uint8_t LED_LEVEL = 96;                             // 0-255; lower = dimmer, less power

// ---- Publishing ------------------------------------------------------------
const char *EVENT_NAME = "speed_survey";
const unsigned PAYLOAD_VERSION = 2;
#define MAX_EVENT_BUFFER 1024
// Published once per boot (format in docs/payload_format.md). The name must not
// start with "speed_survey": the API's event stream matches names by prefix.
const char *STATUS_EVENT_NAME = "ops_status";
const unsigned long STATUS_RETRY_MS = 60000;              // least time between attempts after a failure

// ---- Remote firmware updates (docs/ota.md) ---------------------------------
// Hardware watchdog: resets the Boron if loop() stops running for this long. On
// the Boron it can't be stopped or changed once started, and it keeps counting
// while the Boron sleeps, so it must outlast the low-mode sleep, plus the time
// the modem takes to shut down and wake. The other long waits (a publish on a
// weak link, a failed gauge set-up of about 3 s) refresh it before and after.
constexpr std::chrono::milliseconds WATCHDOG_TIMEOUT = 8min;
static_assert(std::chrono::milliseconds(lowSleepTime) + 3min <= WATCHDOG_TIMEOUT,
              "the watchdog keeps counting while the Boron sleeps: raise WATCHDOG_TIMEOUT with lowSleepTime");
static_assert(WATCHDOG_TIMEOUT <= std::chrono::seconds(131071), "nRF52 watchdog maximum");

// Low mode: while an update downloads, don't sleep (sleeping cancels it). Give up
// if it makes no progress for otaIdleTimeout, or after otaMaxWait in all; the
// download resumes where it stopped at the next wake.
const std::chrono::milliseconds otaIdleTimeout = 2min;
const std::chrono::milliseconds otaMaxWait = 10min;
// Low mode: after updates are turned back on with one waiting in the cloud,
// stay awake this long for it to start.
const std::chrono::milliseconds otaPendingWait = 3min;
// An installed update restarts the Boron after the next successful publish, so
// no counts are lost. If publishing keeps failing, restart anyway after this.
const std::chrono::seconds resetDeferMax = 30min;
const unsigned long RESET_FALLBACK_MS = 60000;           // System.reset() if Device OS hasn't restarted by then

// Updates are turned off while the battery is critically low (a Device OS
// upgrade can take minutes of modem time), but never for long: they come back
// on at UPDATES_ON_PCT, when the gauge can't be read, or after updatesOffMax,
// and then stay on for at least updatesOnMin.
const float UPDATES_OFF_PCT = 15.0f;
const float UPDATES_ON_PCT = 20.0f;
const std::chrono::seconds updatesOffMax = 24h;
const std::chrono::seconds updatesOnMin = 1h;

// Crash-loop protection. CRASH_LOOP_RESETS panics or watchdog resets in a row,
// with no healthy run between them, start recovery mode: the radar stays off
// and the Boron stays online for recoveryTime, so a fixed firmware can be sent.
// A healthy run (a survey published, or healthyRunTime since boot) clears the
// count. A crash in recovery mode starts a second one that lasts
// recoveryTimeLong; a crash in that one goes back to a normal start. Every stage
// ends by itself. Device OS safe mode isn't used: it lasts until the next reset,
// which on a pole may never come. Power-downs and brownouts aren't counted.
const uint8_t CRASH_LOOP_RESETS = 3;
const std::chrono::milliseconds healthyRunTime = 1h;
const std::chrono::milliseconds recoveryTime = 30min;
const std::chrono::milliseconds recoveryTimeLong = 2h;
const uint32_t RECOVERY_DONE_DATA = 0x52454356;           // System.reset() data at the end of recovery mode

// No cloud connection. In low mode every sleep turns the modem off and on, and
// System.sleep() waits for the system thread, so a stuck system thread fires the
// watchdog there. Normal mode never sleeps, so while offline it does the same
// every offlineCycleTime, between windows: a short sleep with the modem and the
// radar off. After offlineResetTime offline, in any mode, the Boron restarts
// once (the unsent counts are lost); not again until it has reached the cloud.
const std::chrono::seconds offlineCycleTime = 1h;
constexpr std::chrono::seconds offlineCycleSleep = 30s;
const std::chrono::seconds offlineResetTime = 24h;
const uint32_t OFFLINE_RESET_DATA = 0x4F46464C;           // System.reset() data for that restart
static_assert(std::chrono::milliseconds(offlineCycleSleep) + 3min <= WATCHDOG_TIMEOUT,
              "the watchdog keeps counting while the Boron sleeps");

// "awake" cloud function: stay awake (normal-mode windows) for up to this long.
const long AWAKE_MAX_MIN = 120;

enum State {
    STATE_WAIT_CONNECTED = 0,
    STATE_RADAR_WARMUP,
    STATE_COLLECT,
    STATE_PUBLISH,
    STATE_SLEEP,
    STATE_FIRMWARE_UPDATE,
    STATE_RECOVERY,
    STATE_RESETTING
};

enum BootAction {
    BOOT_NORMAL = 0,
    BOOT_RECOVERY
};

enum PowerMode : uint8_t {
    MODE_NORMAL = 0,
    MODE_LOW = 1
};

enum Direction : uint8_t {
    DIR_IN = 0,     // coming towards the sensor (positive speed)
    DIR_OUT = 1     // going away (negative speed)
};

struct OpenVehicle {
    bool active = false;
    unsigned long firstMs = 0;
    unsigned long lastMs = 0;
    float peak = 0;       // peak |speed|, mph
    int sign = 1;
    uint16_t reads = 0;
};

// Speed distribution for one direction: vehicle counts in 1 mph bins.
struct DirectionStats {
    uint16_t bins[MAX_TRACK_MPH + 1];
    uint32_t count;
    float maxMph;
};

// One counted vehicle, for the optional per-vehicle list.
struct VehicleRecord {
    uint32_t offsetS;     // seconds after the batch start ("t") when first seen; no upper
                          // limit, a batch can run for days while the device is offline
    int16_t mph;          // peak speed, whole mph; negative = going away
};

// Enlarge Serial1's receive buffer (default 64 bytes, under half a second of
// radar output while a vehicle is in view) so readings aren't lost when loop()
// stalls during a window. The longest stall is the battery read every 10 s: if
// the fuel gauge has lost power, it reloads its battery model, which blocks for
// about 3 s. A bench build also logs every radar line. 1 KB holds about 5 s of
// output. Readings that arrive during a publish are not kept: see STATE_PUBLISH.
// The radar is only sent short commands, so the transmit buffer stays at 64 bytes.
hal_usart_buffer_config_t acquireSerial1Buffer() {
    const size_t rxBufferSize = 1024;
    const size_t txBufferSize = 64;
    hal_usart_buffer_config_t config = {
        .size = sizeof(hal_usart_buffer_config_t),
        .rx_buffer = new (std::nothrow) uint8_t[rxBufferSize],
        .rx_buffer_size = rxBufferSize,
        .tx_buffer = new (std::nothrow) uint8_t[txBufferSize],
        .tx_buffer_size = txBufferSize
    };
    return config;
}

Solar2S battery;
bool batteryStarted = false;  // begin() has been called
float batterySocPct = -1;     // latest reading; -1 = that read failed
int batteryPackMv = -1;
int lipoMv = -1;               // the Boron's own LiPo (JST connector); -1 = none or unreadable
uint8_t batteryFails = 0;     // failed reads in a row

State state = STATE_WAIT_CONNECTED;
PowerMode powerMode = MODE_LOW;
PowerMode batteryMode = MODE_LOW;   // the mode the last good reading calls for (with hysteresis)
bool batteryModeKnown = false;      // there has been a good reading
unsigned long stateTime = 0;
unsigned long lastBatteryCheckMs = 0;
bool radarOn = false;

// A point in time that can be compared across sleeps: the clock if it was set
// (it keeps counting while the Boron sleeps), and millis() as a fallback.
struct Stamp {
    unsigned long ms;
    time_t rtc;           // Time.now(); 0 = clock not set
};

// Firmware update in progress, from the firmware_update system events.
volatile bool otaActive = false;
volatile unsigned long otaLastMs = 0;     // last begin or progress event
bool otaGaveUp = false;                   // low mode: stopped waiting this wake
bool otaExpectBegin = false;              // updates just re-enabled with one pending
unsigned long otaExpectSinceMs = 0;
bool otaInstalled = false;                // firmware_update_complete seen
bool resetWaiting = false;                // Device OS wants to restart (normally an installed update)
Stamp resetSince = {0, 0};
Stamp lastOnline = {0, 0};                // last time the cloud was connected, or boot
Stamp lastModemRestart = {0, 0};
bool updatesHeld = false;                 // updates turned off for a low battery
bool updatesEverHeld = false;
Stamp updatesHeldSince = {0, 0};
Stamp updatesOnSince = {0, 0};

// Crash-loop state. Retained memory survives resets (not power loss); the magic
// number and check value catch garbage after power-up or a layout change.
const uint32_t HEALTH_MAGIC = 0x4F505348;
struct BootHealth {
    uint32_t magic;
    uint16_t fw;          // FIRMWARE_VERSION that wrote it
    uint8_t crashes;      // panics and watchdog resets since the last healthy run
    uint8_t recovery;     // this boot is in recovery mode: 1 = first, 2 = second (longer)
    uint8_t offlineReset; // restarted for a long time offline; cleared on reaching the cloud
    uint32_t check;
};
retained BootHealth health;
int bootResetReason = 0;
uint32_t bootResetData = 0;
uint8_t bootCrashes = 0;
unsigned long bootMs = 0;
bool recoveryMode = false;
unsigned long recoveryLengthMs = 0;
bool statusSent = false;
unsigned long statusTries = 0;
unsigned long lastStatusTryMs = 0;

// "awake" cloud function
bool awakeRequested = false;
unsigned long awakeStartMs = 0;
unsigned long awakeLengthMs = 0;

char rxBuffer[LINE_BUFFER_SIZE];
int bufferIndex = 0;
int sensorBaud = SENSOR_BAUD_PRIMARY;

// Current listening window
unsigned long windowStartMs = 0;
unsigned long windowLengthMs = 0;
bool windowRunning = false;

// Current batch: everything not yet published. It can span several windows
// if a publish fails, and is cleared only after a successful publish.
OpenVehicle openVehicle;
DirectionStats stats[2];
uint32_t rejectedCount = 0;
VehicleRecord vehicleList[MAX_VEHICLE_LIST];
uint16_t vehicleListCount = 0;
bool vehicleListFull = false;  // more vehicles than MAX_VEHICLE_LIST: list not sent
bool batchStarted = false;
unsigned long batchStartMs = 0;
time_t batchStartUnix = 0;    // 0 = clock wasn't set when the batch started
unsigned long listenedMs = 0; // radar listening time covered by this batch

char eventBuffer[MAX_EVENT_BUFFER + 1];

void setRadarPower(bool on);
void showDirection(int sign);
void releaseLed();
void configureRadar();
bool parseSpeedLine(const char *line, float &speed);
void initSensorUart();
bool trySensorBaud(int baud);
void clearSerial1Buffer();
void readBattery();
void readLipo();
void updatePowerMode();
void startWindow();
void endWindow();
void resetBatch();
void collectSensorData();
void addReading(float speed, unsigned long nowMs);
void closeOpenVehicle();
bool openVehicleExpired(unsigned long nowMs);
time_t batchStartTime();
int percentileMph(const DirectionStats &s, unsigned pct);
int formatSurvey(char *buf, size_t cap, bool withHistogram, bool withVehicles);
uint32_t vehicleOffsetS(unsigned long atMs);
bool publishSurvey();
void finishBatch();
void beginWarmup();
void goToSleep();
void firmwareUpdateHandler(system_event_t event, int param);
uint32_t healthCheckValue(const BootHealth &h);
void saveHealth();
BootAction checkBootHealth();
void markHealthy();
void startRecoveryMode();
Stamp stampNow();
unsigned long secondsSince(const Stamp &s);
bool batteryCritical();
bool stayAwakeActive();
int awakeFunction(String arg);
bool publishStatus();
void publishStatusIfDue();
void noteResetPending();
bool restartForUpdate();
bool otaWaitWanted(unsigned long nowMs);
void manageUpdateHold();
void noteOnline();
bool handleLongOffline();
void restartModem();

// ============================================================================
// Setup
// ============================================================================
void setup() {
    // Crash-loop check and watchdog first, before anything that could hang or crash.
    BootAction action = checkBootHealth();
    Watchdog.init(WatchdogConfiguration().timeout(WATCHDOG_TIMEOUT));
    Watchdog.start();
    bootMs = millis();
    lastOnline = stampNow();
    lastModemRestart = lastOnline;

    System.on(firmware_update, firmwareUpdateHandler);

    Serial.begin(9600);
    waitFor(Serial.isConnected, 10000);
    Log.info("Boron speed survey started: firmware %d, Device OS %s, reset reason %d (%lu), %u crashes",
             FIRMWARE_VERSION, System.version().c_str(), bootResetReason, (unsigned long)bootResetData, (unsigned)bootCrashes);

    if (action == BOOT_RECOVERY) {
        startRecoveryMode();
        return;
    }

    // Hold the restart that applies a downloaded update until the batch is
    // published (see restartForUpdate()).
    System.disableReset();

    if (RADAR_POWER_PIN >= 0) {
        pinMode(RADAR_POWER_PIN, OUTPUT);
    }
    setRadarPower(true);
    delay(RADAR_BOOT_MS);
    initSensorUart();
    configureRadar();

    readBattery();
    updatePowerMode();
    resetBatch();

    // Cloud functions must be registered before connecting.
    Particle.function("awake", awakeFunction);

    Cellular.on();
    Particle.connect();
    stateTime = millis();

    if (powerMode == MODE_NORMAL) {
        // Start logging straight away; the first publish waits for the cloud.
        clearSerial1Buffer();
        startWindow();
        state = STATE_COLLECT;
    }
    else {
        setRadarPower(false);   // don't run the radar while waiting to connect
        state = STATE_WAIT_CONNECTED;
    }
}

// ============================================================================
// Main state machine
// ============================================================================
void loop() {
    Watchdog.refresh();
    // (In recovery mode the count is already 0.)
    if (health.crashes != 0 && millis() - bootMs >= (unsigned long)healthyRunTime.count()) {
        markHealthy();
    }
    if (Particle.connected()) {
        noteOnline();
    }
    noteResetPending();

    switch (state) {
    case STATE_WAIT_CONNECTED:
        if (Particle.connected()) {
            Log.info("connected to the cloud in %lu ms", millis() - stateTime);
            manageUpdateHold();
            publishStatusIfDue();
            beginWarmup();
        }
        else if (millis() - stateTime >= (unsigned long)connectMaxTime.count()) {
            Log.info("no cloud connection after %lu s", (unsigned long)(connectMaxTime.count() / 1000));
            if (powerMode == MODE_NORMAL) {
                beginWarmup();          // log offline; the system keeps trying to connect
            }
            else {
                state = STATE_SLEEP;
            }
        }
        break;

    case STATE_RADAR_WARMUP:
        clearSerial1Buffer();
        if (millis() - stateTime >= RADAR_BOOT_MS) {
            configureRadar();
            bufferIndex = 0;
            startWindow();
            state = STATE_COLLECT;
        }
        break;

    case STATE_COLLECT: {
        collectSensorData();
        unsigned long now = millis();

        if (powerMode == MODE_NORMAL && now - lastBatteryCheckMs >= BATTERY_CHECK_MS) {
            readBattery();
            lastBatteryCheckMs = now;
        }

        unsigned long elapsed = now - windowStartMs;
        if (elapsed >= windowLengthMs) {
            // Let a vehicle that is still in view finish, up to WINDOW_OVERRUN_MS.
            if (!openVehicle.active || openVehicleExpired(now) ||
                elapsed >= windowLengthMs + WINDOW_OVERRUN_MS) {
                endWindow();
                state = STATE_PUBLISH;
            }
        }
        break;
    }

    case STATE_PUBLISH:
        // Particle.publish() blocks until the cloud acknowledges the event, which can
        // take several seconds on a weak cellular link. Readings that arrive meanwhile
        // are not counted: no window is running, and beginWarmup() clears Serial1
        // before the next one starts. "w" counts only window time, so rates stay
        // correct; like the sleep in low mode, this is a gap in sampling, not a bias.
        publishStatusIfDue();
        if (!Particle.connected()) {
            Log.info("cloud not connected, keeping this window's counts for the next publish");
        }
        else if (publishSurvey()) {
            resetBatch();
        }
        else {
            Log.info("publish failed, keeping this window's counts for the next publish");
        }
        if (restartForUpdate() || handleLongOffline()) {
            break;
        }
        finishBatch();
        break;

    case STATE_SLEEP: {
        // Low mode only. The batch has been published, or is kept across the sleep.
        if (restartForUpdate() || handleLongOffline()) {
            break;
        }
        if (stayAwakeActive()) {
            updatePowerMode();
            beginWarmup();
            break;
        }
        unsigned long now = millis();
        if (!otaGaveUp && otaWaitWanted(now)) {
            // Sleeping would cancel the download. Wait with the radar off.
            Log.info("firmware update in progress: staying awake");
            setRadarPower(false);
            releaseLed();
            state = STATE_FIRMWARE_UPDATE;
            stateTime = now;
            break;
        }
        goToSleep();
        break;
    }

    case STATE_FIRMWARE_UPDATE: {
        unsigned long now = millis();
        if (System.resetPending()) {
            state = STATE_SLEEP;            // installed: STATE_SLEEP restarts the Boron
        }
        else if (!otaWaitWanted(now)) {
            Log.info("firmware update ended or stalled");
            otaActive = false;
            otaExpectBegin = false;
            otaGaveUp = true;               // don't wait again until the next wake
            state = STATE_SLEEP;
        }
        else if (now - stateTime >= (unsigned long)otaMaxWait.count()) {
            // Sleeping cancels the transfer; it resumes after the next wake.
            Log.info("firmware update not finished after %lu s: sleeping, it resumes next wake",
                     (unsigned long)(otaMaxWait.count() / 1000));
            otaGaveUp = true;
            state = STATE_SLEEP;
        }
        break;
    }

    case STATE_RECOVERY: {
        // Radar off; online, waiting for a fixed firmware. Resets are enabled, so
        // an update restarts the Boron as soon as it's installed.
        unsigned long now = millis();
        publishStatusIfDue();
        bool updating = otaActive && now - otaLastMs < (unsigned long)otaIdleTimeout.count();
        unsigned long inRecovery = now - stateTime;
        if ((inRecovery >= recoveryLengthMs && !updating) ||
            inRecovery >= recoveryLengthMs + (unsigned long)otaMaxWait.count()) {
            Log.info("recovery mode: no update after %lu s; restarting normally", inRecovery / 1000UL);
            System.reset(RECOVERY_DONE_DATA);
            state = STATE_RESETTING;
            stateTime = now;
        }
        break;
    }

    case STATE_RESETTING:
        // Device OS restarts a few seconds after System.enableReset(). If it hasn't
        // after a minute, restart directly: any restart applies an installed update.
        if (millis() - stateTime >= RESET_FALLBACK_MS) {
            Log.warn("no restart yet: calling System.reset()");
            System.reset();
            stateTime = millis();
        }
        break;
    }
}

void beginWarmup() {
    if (radarOn) {
        clearSerial1Buffer();
        bufferIndex = 0;
        startWindow();
        state = STATE_COLLECT;
        return;
    }
    setRadarPower(true);
    stateTime = millis();
    state = STATE_RADAR_WARMUP;
}

// After a window's publish attempt: pick the mode for the next window.
void finishBatch() {
    readBattery();
    lastBatteryCheckMs = millis();
    updatePowerMode();
    manageUpdateHold();

    if (powerMode == MODE_NORMAL) {
        beginWarmup();      // radar already on: starts the next window right away
    }
    else {
        state = STATE_SLEEP;
    }
}

void goToSleep() {
    releaseLed();
    setRadarPower(false);
    battery.solarPowerDown();

    Log.info("battery %.1f %%, low-power mode: sleeping %ld s", batterySocPct, (long)lowSleepTime.count());

    SystemSleepConfiguration config;
    config.mode(SystemSleepMode::ULTRA_LOW_POWER).duration(lowSleepTime);
    if (LOW_SLEEP_KEEPS_NETWORK) {
        // Network standby: the modem stays registered while the Boron sleeps.
        // Particle: "If you are sleeping less than 10 minutes, you should never use
        // a cellular off mode": the SIM may be banned for aggressive reconnection
        // (docs.particle.io/reference/device-os/sleep/). It also makes the wake-up
        // reconnect take seconds, not a full network attach.
        config.network(NETWORK_INTERFACE_CELLULAR);
    }
    // The watchdog keeps counting while the Boron sleeps (WATCHDOG_TIMEOUT allows for it).
    Watchdog.refresh();
    System.sleep(config);
    Watchdog.refresh();

    // Execution continues here after waking; RAM is kept in ULTRA_LOW_POWER.
    // Sleeping cancelled any update download; it resumes after the next connect.
    otaActive = false;
    otaGaveUp = false;
    otaExpectBegin = false;
    battery.solarWake();
    readBattery();
    updatePowerMode();
    Log.info("woke: battery %.1f %%, mode %s", batterySocPct, powerMode == MODE_NORMAL ? "normal" : "low");

    Particle.connect();
    state = STATE_WAIT_CONNECTED;
    stateTime = millis();
}

// ============================================================================
// Battery (Solar 2S)
// ============================================================================
void readBattery() {
    // begin() is called once. If the gauge is missing or its set-up fails,
    // update() keeps trying the set-up itself, at most every
    // Solar2S::CONFIG_RETRY_MS (a failed set-up blocks for about 3 s), and finds
    // a gauge that is connected later. Calling begin() again would skip that limit.
    if (!batteryStarted) {
        batteryStarted = true;
        Solar2SConfig cfg;
        cfg.cellCapacity_mAh = CELL_CAPACITY_MAH;
        if (!battery.begin(Wire, -1, -1, cfg)) {
            Log.warn("Solar 2S fuel gauge not responding or not set up (error 0x%x)", (unsigned)battery.lastError());
        }
    }

    if (battery.update() && battery.reading().valid) {
        batterySocPct = battery.stateOfCharge();
        batteryPackMv = (int)lroundf(battery.packVoltage() * 1000.0f);
        batteryFails = 0;
    }
    else {
        batterySocPct = -1;
        batteryPackMv = -1;
        if (batteryFails == 0) {
            Log.warn("fuel gauge read failed (error 0x%x)", (unsigned)battery.lastError());
        }
        if (batteryFails < 255) {
            batteryFails++;
        }
    }
    readLipo();
}

// The LiPo on the Boron's battery connector, from the Boron's built-in fuel gauge
// (separate from the Solar 2S gauge, on its own I2C bus).
void readLipo() {
    int st = System.batteryState();
    float v = (st == BATTERY_STATE_UNKNOWN || st == BATTERY_STATE_DISCONNECTED) ? -1.0f : FuelGauge().getVCell();
    // getVCell() returns -1 on an I2C error; anything outside a LiPo's range is a bad read.
    lipoMv = (v >= 2.5f && v <= 4.5f) ? (int)lroundf(v * 1000.0f) : -1;
}

void updatePowerMode() {
    PowerMode previous = powerMode;

    // The 50/55 % hysteresis follows the battery readings only, so a spell with
    // the gauge unreadable doesn't reset it.
    if (batterySocPct >= 0) {
        if (!batteryModeKnown) {
            batteryMode = batterySocPct >= LOW_POWER_ENTER_PCT ? MODE_NORMAL : MODE_LOW;
        }
        else if (batteryMode == MODE_NORMAL && batterySocPct < LOW_POWER_ENTER_PCT) {
            batteryMode = MODE_LOW;
        }
        else if (batteryMode == MODE_LOW && batterySocPct >= LOW_POWER_EXIT_PCT) {
            batteryMode = MODE_NORMAL;
        }
        batteryModeKnown = true;
    }

    if (BENCH_FORCE_NORMAL) {
        powerMode = MODE_NORMAL;
    }
    else if (stayAwakeActive()) {
        powerMode = MODE_NORMAL;                    // "awake" cloud function
    }
    else if (batteryModeKnown && batteryFails < BATTERY_FAILS_UNKNOWN) {
        powerMode = batteryMode;
    }
    else {
        powerMode = MODE_LOW;                       // unknown: protect the battery
    }

    if (powerMode != previous) {
        Log.info("power mode -> %s (battery %.1f %%)", powerMode == MODE_NORMAL ? "normal" : "low", batterySocPct);
    }
}

// ============================================================================
// Radar
// ============================================================================
void setRadarPower(bool on) {
    if (RADAR_POWER_PIN >= 0) {
        digitalWrite(RADAR_POWER_PIN, on ? HIGH : LOW);
    }
    radarOn = on || RADAR_POWER_PIN < 0;
}

// Send the radar its settings. It keeps them only until it's powered off.
void configureRadar() {
    for (const char *cmd : RADAR_SETUP_COMMANDS) {
        Serial1.print(cmd);
        delay(100);
        Log.info("radar setup: sent %s", cmd);
    }
}

// Take over the RGB LED and show the direction of the vehicle in view.
void showDirection(int sign) {
    if (!SHOW_DIRECTION_ON_LED) {
        return;
    }
    RGB.control(true);
    if (sign < 0) {
        RGB.color(0, 0, LED_LEVEL);     // going away: blue
    }
    else {
        RGB.color(LED_LEVEL, 0, 0);     // coming: red
    }
}

// Hand the LED back to Device OS (cloud status).
void releaseLed() {
    if (SHOW_DIRECTION_ON_LED && RGB.controlled()) {
        RGB.control(false);
    }
}

void initSensorUart() {
    if (trySensorBaud(SENSOR_BAUD_PRIMARY)) {
        sensorBaud = SENSOR_BAUD_PRIMARY;
        return;
    }
    if (trySensorBaud(SENSOR_BAUD_FALLBACK)) {
        sensorBaud = SENSOR_BAUD_FALLBACK;
        return;
    }
    sensorBaud = SENSOR_BAUD_PRIMARY;
    Serial1.begin(sensorBaud);
    Log.warn("sensor baud auto-detect failed; defaulting to 19200");
}

bool trySensorBaud(int baud) {
    Serial1.end();
    delay(50);
    Serial1.begin(baud);
    delay(150);
    clearSerial1Buffer();

    // Query current interface settings (AN-014-C: I? command). OPS243 commands
    // take no line ending; a trailing \r\n is read as extra (unknown) commands.
    Serial1.print("I?");

    // Log every line that comes back. A reply that is only "I?" could be the
    // radar echoing the command, or the Boron's TX looped back to its own RX.
    unsigned long start = millis();
    char line[LINE_BUFFER_SIZE];
    int idx = 0;
    int lines = 0;
    int otherLines = 0;
    size_t bytes = 0;

    while (millis() - start < 1500) {
        while (Serial1.available()) {
            char c = (char)Serial1.read();
            bytes++;
            if (c == '\n') {
                line[idx] = '\0';
                if (idx > 0) {
                    lines++;
                    if (strcmp(line, "I?") != 0) {
                        otherLines++;
                    }
                    Log.info("radar reply @%d: \"%s\"", baud, line);
                }
                idx = 0;
            }
            else if (c != '\r' && idx < LINE_BUFFER_SIZE - 1) {
                line[idx++] = c;
            }
        }
        delay(10);
    }

    Log.info("radar check @%d: %u bytes, %d lines (%d other than an echo of I?)",
             baud, (unsigned)bytes, lines, otherLines);
    if (lines > 0 && otherLines == 0) {
        Log.warn("only an echo of I? came back: the radar may not be answering");
    }
    return bytes > 0;
}

void clearSerial1Buffer() {
    while (Serial1.available()) {
        (void)Serial1.read();
    }
}

// ============================================================================
// Windows, batches and vehicle detection
// ============================================================================
void startWindow() {
    windowStartMs = millis();
    windowLengthMs = (unsigned long)(powerMode == MODE_NORMAL ? normalWindow : lowWindow).count();
    windowRunning = true;
    openVehicle.active = false;

    if (!batchStarted) {
        batchStarted = true;
        batchStartMs = windowStartMs;
        batchStartUnix = Time.isValid() ? Time.now() : 0;
        listenedMs = 0;
    }
}

void endWindow() {
    closeOpenVehicle();
    listenedMs += millis() - windowStartMs;
    windowRunning = false;
}

void resetBatch() {
    memset(stats, 0, sizeof(stats));
    rejectedCount = 0;
    vehicleListCount = 0;
    vehicleListFull = false;
    batchStarted = false;
}

// Unix time of the batch start. If the clock wasn't set then (offline boot),
// work it out from millis() once the clock is set; that holds because the Boron
// hasn't slept since. The result is kept, so every publish of the batch sends
// the same "t" (working it out again could differ by a second), which lets a
// consumer recognise a merged republish.
time_t batchStartTime() {
    if (batchStartUnix == 0 && Time.isValid()) {
        batchStartUnix = Time.now() - (time_t)((millis() - batchStartMs) / 1000UL);
    }
    return batchStartUnix;
}

unsigned long rawBytes = 0;
unsigned long rawLines = 0;
unsigned long rawStatsMs = 0;

void collectSensorData() {
    if (USB_PASSTHROUGH && Serial.available()) {
        char sent[16];
        size_t n = 0;
        while (Serial.available()) {
            int c = Serial.read();
            Serial1.write((uint8_t)c);
            if (n < sizeof(sent) - 1) {
                sent[n++] = (c >= 32 && c < 127) ? (char)c : '.';
            }
        }
        sent[n] = '\0';
        Serial1.flush();
        Log.info("usb -> radar: \"%s\"", sent);
    }

    while (Serial1.available()) {
        char c = (char)Serial1.read();
        rawBytes++;
        if (c == '\n') {
            rxBuffer[bufferIndex] = '\0';
            rawLines++;
            if (LOG_RAW_LINES) {
                Log.info("radar: \"%s\"", rxBuffer);
            }
            float speed;
            if (parseSpeedLine(rxBuffer, speed) && windowRunning) {
                addReading(INVERT_DIRECTION ? -speed : speed, millis());
            }
            bufferIndex = 0;
        }
        // NUL bytes (line noise, the radar powering up) are skipped like CR, so
        // they can't cut a line short.
        else if (c != '\r' && c != '\0' && bufferIndex < LINE_BUFFER_SIZE - 1) {
            rxBuffer[bufferIndex++] = c;
        }
    }

    if (openVehicleExpired(millis())) {
        closeOpenVehicle();
    }

    if (LOG_RAW_LINES && millis() - rawStatsMs >= 10000) {
        Log.info("radar: %lu bytes, %lu lines in the last %lu s (radar power %s)",
                 rawBytes, rawLines, (millis() - rawStatsMs) / 1000UL, radarOn ? "on" : "off");
        rawBytes = 0;
        rawLines = 0;
        rawStatsMs = millis();
    }
}

// Accepts a bare number ("23.4", taken as mph) or a unit-labelled speed
// ("mph",23.4 or "mps",-1.2), and returns the speed in mph whatever unit the
// radar is set to. Rejects distance lines from the OPS243-C ("m",2.0, "ft",6.5),
// JSON replies and command echoes. The number must be plain decimal, followed by
// the end of the line, a comma or a space, so lines garbled by a wrong baud rate
// or lost bytes ("12.3abc", "nan", "1e30") aren't counted.
bool parseSpeedLine(const char *line, float &speedMph) {
    static const struct { const char *unit; float toMph; } SPEED_UNITS[] = {
        { "mph", 1.0f },
        { "mps", 2.236936f },     // m/s (the OPS243 default)
        { "kmph", 0.621371f },
        { "kph", 0.621371f },
        { "fps", 0.681818f },
        { "cmps", 0.02236936f },
    };

    const char *num = line;
    float factor = 1.0f;
    if (*line == '"') {
        const char *close = strchr(line + 1, '"');
        if (close == nullptr || close[1] != ',') {
            return false;
        }
        size_t unitLen = (size_t)(close - (line + 1));
        bool known = false;
        for (const auto &u : SPEED_UNITS) {
            if (strlen(u.unit) == unitLen && strncmp(line + 1, u.unit, unitLen) == 0) {
                factor = u.toMph;
                known = true;
                break;
            }
        }
        if (!known) {
            return false;                   // a distance line, or a unit we don't know
        }
        num = close + 2;
    }
    const char *p = num;
    while (*p == ' ') {
        p++;
    }
    if (*p == '+' || *p == '-') {
        p++;
    }
    int digits = 0;
    int dots = 0;
    for (; (*p >= '0' && *p <= '9') || *p == '.'; p++) {
        if (*p == '.') {
            dots++;
        }
        else {
            digits++;
        }
    }
    if (digits == 0 || dots > 1 || (*p != '\0' && *p != ',' && *p != ' ' && *p != '\t')) {
        return false;
    }
    float mph = strtof(num, nullptr) * factor;
    if (!(fabsf(mph) <= MAX_READING_MPH)) {         // also catches a 255-digit line (inf)
        return false;
    }
    speedMph = mph;
    return true;
}

bool openVehicleExpired(unsigned long nowMs) {
    return openVehicle.active && nowMs - openVehicle.lastMs >= VEHICLE_GAP_MS;
}

void addReading(float speed, unsigned long nowMs) {
    float mag = fabsf(speed);
    if (mag < MIN_READING_MPH) {
        return;
    }
    int sign = speed < 0 ? -1 : 1;

    if (openVehicle.active && (nowMs - openVehicle.lastMs >= VEHICLE_GAP_MS || sign != openVehicle.sign)) {
        closeOpenVehicle();
    }

    if (!openVehicle.active) {
        openVehicle.active = true;
        openVehicle.firstMs = nowMs;
        openVehicle.peak = 0;
        openVehicle.sign = sign;
        openVehicle.reads = 0;
        showDirection(sign);
    }
    openVehicle.lastMs = nowMs;
    if (mag > openVehicle.peak) {
        openVehicle.peak = mag;
    }
    if (openVehicle.reads < 0xFFFF) {
        openVehicle.reads++;
    }
}

// The vehicle has left the beam: add its peak speed to the survey.
void closeOpenVehicle() {
    if (!openVehicle.active) {
        return;
    }
    openVehicle.active = false;
    releaseLed();

    bool counted = openVehicle.reads >= MIN_READS && openVehicle.peak >= MIN_VEHICLE_MPH;
    Log.info("vehicle: %.1f mph %s, %u readings%s", openVehicle.peak,
             openVehicle.sign < 0 ? "out" : "in", (unsigned)openVehicle.reads,
             counted ? "" : " (not counted)");
    if (!counted) {
        rejectedCount++;
        return;
    }

    DirectionStats &s = stats[openVehicle.sign < 0 ? DIR_OUT : DIR_IN];
    long mph = lroundf(openVehicle.peak);
    if (mph > MAX_TRACK_MPH) {
        mph = MAX_TRACK_MPH;
    }
    if (s.bins[mph] < 0xFFFF) {
        s.bins[mph]++;
    }
    s.count++;
    if (openVehicle.peak > s.maxMph) {
        s.maxMph = openVehicle.peak;
    }

    if (vehicleListCount < MAX_VEHICLE_LIST) {
        vehicleList[vehicleListCount].offsetS = vehicleOffsetS(openVehicle.firstMs);
        vehicleList[vehicleListCount].mph = (int16_t)(openVehicle.sign < 0 ? -mph : mph);
        vehicleListCount++;
    }
    else {
        vehicleListFull = true;
    }
}

// Seconds from the batch start to a millis() time. Uses the clock when it's set,
// because millis() doesn't count while the Boron sleeps and a batch whose publish
// failed in low mode spans a sleep.
uint32_t vehicleOffsetS(unsigned long atMs) {
    long offset;
    time_t start = batchStartTime();
    if (start != 0 && Time.isValid()) {
        offset = (long)(Time.now() - start) - (long)((millis() - atMs) / 1000UL);
    }
    else {
        offset = (long)((atMs - batchStartMs) / 1000UL);
    }
    if (offset < 0) {
        offset = 0;
    }
    return (uint32_t)offset;
}

// ============================================================================
// Payload (see docs/payload_format.md)
// {"v":2,"t":1764400000,"w":300,"m":0,"b":87,"mv":7920,"q":3,
//  "in":{"n":42,"p50":27,"p85":33,"max":48,"h":[0,0,0,0,3,10,15,9,4,1]},
//  "out":{"n":0},"veh":[[12,27],[40,-31],...]}
// "veh" (every counted vehicle: [seconds after t, signed mph]) is included only
// when it fits; its presence means the list is complete.
// ============================================================================
struct JsonWriter {
    char *buf;
    size_t cap;
    size_t len;   // length the full output needs, even past cap

    JsonWriter(char *b, size_t c) : buf(b), cap(c), len(0) {
        if (buf != nullptr && cap > 0) {
            buf[0] = '\0';
        }
    }

    [[gnu::format(printf, 2, 3)]] void add(const char *fmt, ...) {
        va_list args;
        va_start(args, fmt);
        char *dst = (buf != nullptr && len < cap) ? buf + len : nullptr;
        size_t room = dst ? cap - len : 0;
        int n = vsnprintf(dst, room, fmt, args);
        va_end(args);
        if (n > 0) {
            len += (size_t)n;
        }
    }
};

// Speed (whole mph) at or below which pct % of vehicles fall. -1 if no vehicles.
int percentileMph(const DirectionStats &s, unsigned pct) {
    if (s.count == 0) {
        return -1;
    }
    uint32_t rank = (s.count * pct + 99) / 100;     // ceil(count * pct / 100)
    if (rank == 0) {
        rank = 1;
    }
    uint32_t cumulative = 0;
    for (int mph = 0; mph <= MAX_TRACK_MPH; mph++) {
        cumulative += s.bins[mph];
        if (cumulative >= rank) {
            return mph;
        }
    }
    return MAX_TRACK_MPH;
}

static void addDirection(JsonWriter &w, const char *name, const DirectionStats &s, bool withHistogram) {
    w.add(",\"%s\":{\"n\":%lu", name, (unsigned long)s.count);
    if (s.count > 0) {
        w.add(",\"p50\":%d,\"p85\":%d,\"max\":%ld",
              percentileMph(s, 50), percentileMph(s, 85), lroundf(s.maxMph));
        if (withHistogram) {
            uint32_t h[HIST_BINS] = {0};
            for (int mph = 0; mph <= MAX_TRACK_MPH; mph++) {
                int bin = mph / HIST_BIN_MPH;
                h[bin < HIST_BINS ? bin : HIST_BINS - 1] += s.bins[mph];
            }
            int last = HIST_BINS - 1;
            while (last > 0 && h[last] == 0) {
                last--;                     // drop trailing empty bins
            }
            w.add(",\"h\":[");
            for (int i = 0; i <= last; i++) {
                w.add("%s%lu", i ? "," : "", (unsigned long)h[i]);
            }
            w.add("]");
        }
    }
    w.add("}");
}

// Returns the length the payload needs, which may be more than cap (like snprintf).
int formatSurvey(char *buf, size_t cap, bool withHistogram, bool withVehicles) {
    JsonWriter w(buf, cap);
    w.add("{\"v\":%u,\"t\":%lu,\"w\":%lu,\"m\":%u,\"b\":%d,\"mv\":%d,\"lv\":%d,\"q\":%lu",
          PAYLOAD_VERSION,
          (unsigned long)batchStartTime(),
          listenedMs / 1000UL,
          (unsigned)powerMode,
          batterySocPct < 0 ? -1 : (int)lroundf(batterySocPct),
          batteryPackMv,
          lipoMv,
          (unsigned long)rejectedCount);
    addDirection(w, "in", stats[DIR_IN], withHistogram);
    addDirection(w, "out", stats[DIR_OUT], withHistogram);
    if (withVehicles && !vehicleListFull) {
        w.add(",\"veh\":[");
        for (uint16_t i = 0; i < vehicleListCount; i++) {
            w.add("%s[%lu,%d]", i ? "," : "", (unsigned long)vehicleList[i].offsetS, (int)vehicleList[i].mph);
        }
        w.add("]");
    }
    w.add("}");
    return (int)w.len;
}

// One event per window, whatever the traffic. An empty window still publishes,
// so Node-RED can tell "no traffic" from "offline".
bool publishSurvey() {
    size_t maxLen = (size_t)Particle.maxEventDataSize();
    if (maxLen > MAX_EVENT_BUFFER) {
        maxLen = MAX_EVENT_BUFFER;
    }

    // Largest form that fits, so it's always one event (one data operation):
    //   1. summary + histograms + every vehicle (light traffic: up to about 50 vehicles)
    //   2. summary + histograms (busy road; the summary alone stays under 500 bytes)
    //   3. summary only, if a device ever reports a smaller limit
    // Never truncate the JSON.
    bool withHistogram = true;
    bool withVehicles = !vehicleListFull && (size_t)formatSurvey(nullptr, 0, true, true) <= maxLen;
    if (!withVehicles) {
        withHistogram = (size_t)formatSurvey(nullptr, 0, true, false) <= maxLen;
        if (!withHistogram) {
            Log.warn("survey doesn't fit in %u bytes; sending it without histograms", (unsigned)maxLen);
        }
    }
    formatSurvey(eventBuffer, sizeof(eventBuffer), withHistogram, withVehicles);

    // A publish blocks until the cloud acknowledges it, which can take a while
    // on a weak link.
    Watchdog.refresh();
    bool ok = Particle.publish(EVENT_NAME, eventBuffer, PRIVATE);
    Watchdog.refresh();
    if (ok) {
        Log.info("published survey: %lu in, %lu out, %lu not counted, %s (%u bytes)",
                 (unsigned long)stats[DIR_IN].count, (unsigned long)stats[DIR_OUT].count,
                 (unsigned long)rejectedCount, withVehicles ? "with vehicle list" : "summary only",
                 (unsigned)strlen(eventBuffer));
        markHealthy();
    }
    return ok;
}

// ============================================================================
// Remote firmware updates (docs/ota.md)
// ============================================================================
void firmwareUpdateHandler(system_event_t event, int param) {
    (void)event;
    // The firmware_update_* constants are unsigned (firmware_update_failed is
    // (unsigned)-1), so compare instead of switch: a switch on the int param is
    // a narrowing error in Device OS 6.x.
    unsigned p = (unsigned)param;
    if (p == (unsigned)firmware_update_begin || p == (unsigned)firmware_update_progress) {
        otaLastMs = millis();
        otaActive = true;
        otaExpectBegin = false;
    }
    else if (p == (unsigned)firmware_update_complete || p == (unsigned)firmware_update_failed) {
        otaActive = false;
        if (p == (unsigned)firmware_update_complete) {
            otaInstalled = true;
        }
    }
}

// Low mode: is there a reason not to sleep yet? On the Boron, Device OS 6.x
// doesn't time out a stalled download itself (the 5-minute timeout is for Gen 2
// only), so otaIdleTimeout is what ends the wait for one that stops sending data.
bool otaWaitWanted(unsigned long nowMs) {
    if (otaActive && nowMs - otaLastMs < (unsigned long)otaIdleTimeout.count()) {
        return true;
    }
    return otaExpectBegin && nowMs - otaExpectSinceMs < (unsigned long)otaPendingWait.count();
}

void noteResetPending() {
    if (!resetWaiting && System.resetPending()) {
        resetWaiting = true;
        resetSince = stampNow();
        Log.info("Device OS wants to restart (firmware update installed?): restarting after the next publish");
    }
}

// Device OS wants to restart to apply an installed update (System.disableReset()
// holds it). Called only between windows: right after a publish attempt, and
// before a low-mode sleep. Restarts if the batch is empty (just published, or no
// window has run), or if it has waited resetDeferMax for a publish to succeed;
// then the unsent counts are lost, but the update isn't held off for ever.
// Device OS also asks for a restart after a cloud settings change (server moved,
// keys restored). It disconnects first and reconnects only after the restart, so
// a publish can't succeed: without a completed update, offline, restart now.
// Returns true if the Boron is restarting.
bool restartForUpdate() {
    if (!resetWaiting) {
        return false;
    }
    if (!otaInstalled && !Particle.connected()) {
        Log.warn("restart requested by Device OS, not for an update, and offline: restarting now");
    }
    else if (batchStarted) {
        unsigned long waited = secondsSince(resetSince);
        if (waited < (unsigned long)resetDeferMax.count()) {
            return false;               // keep the counts until they're published
        }
        Log.warn("update waited %lu s for a publish: restarting, %lu vehicles in this batch not sent",
                 waited, (unsigned long)(stats[DIR_IN].count + stats[DIR_OUT].count));
    }
    else {
        Log.info("batch published: restarting to apply the firmware update");
    }
    releaseLed();
    setRadarPower(false);
    System.enableReset();
    state = STATE_RESETTING;
    stateTime = millis();
    return true;
}

// Turns updates off while the battery is critically low, and back on. Called
// after each window and on connecting. Never leaves them off for long: see
// UPDATES_OFF_PCT. A reset turns them back on too, and the cloud can force an
// update through (firmware_updates_forced).
void manageUpdateHold() {
    if (updatesHeld) {
        bool expired = secondsSince(updatesHeldSince) >= (unsigned long)updatesOffMax.count();
        if (batterySocPct < 0 || batterySocPct >= UPDATES_ON_PCT || expired) {
            Log.info("firmware updates on again (battery %.1f %%%s)", batterySocPct, expired ? ", time limit" : "");
            System.enableUpdates();
            updatesHeld = false;
            updatesOnSince = stampNow();
            if (System.updatesPending()) {
                // The cloud sends a waiting update as soon as updates are on.
                otaExpectBegin = true;
                otaExpectSinceMs = millis();
            }
        }
    }
    else if (batteryCritical() && Particle.connected() && !otaActive &&
             (!updatesEverHeld || secondsSince(updatesOnSince) >= (unsigned long)updatesOnMin.count())) {
        Log.info("battery %.1f %%: firmware updates off until it recovers", batterySocPct);
        System.disableUpdates();       // only while connected (Device OS docs)
        updatesHeld = true;
        updatesEverHeld = true;
        updatesHeldSince = stampNow();
    }
}

// ---- Long time offline (see offlineCycleTime) ---------------------------------
void noteOnline() {
    lastOnline = stampNow();
    if (health.offlineReset) {
        health.offlineReset = 0;
        saveHealth();
    }
}

// Called between windows, like restartForUpdate(). Returns true if the Boron is
// restarting.
bool handleLongOffline() {
    if (Particle.connected()) {
        return false;
    }
    unsigned long offline = secondsSince(lastOnline);
    if (offline >= (unsigned long)offlineResetTime.count() && !health.offlineReset) {
        Log.warn("no cloud connection for %lu h: restarting, %lu vehicles in this batch not sent",
                 offline / 3600UL, (unsigned long)(stats[DIR_IN].count + stats[DIR_OUT].count));
        health.offlineReset = 1;
        saveHealth();
        releaseLed();
        setRadarPower(false);
        System.reset(OFFLINE_RESET_DATA);
        state = STATE_RESETTING;
        stateTime = millis();
        return true;
    }
    if (powerMode == MODE_NORMAL && offline >= (unsigned long)offlineCycleTime.count() &&
        secondsSince(lastModemRestart) >= (unsigned long)offlineCycleTime.count()) {
        restartModem();
    }
    return false;
}

// Normal mode, offline: a short sleep, which turns the modem off and on again
// (Device OS suspends the cellular interface for a sleep and restores it after).
// If the system thread is stuck, System.sleep() never returns and the watchdog
// restarts the Boron. The batch stays in RAM; the radar is off meanwhile, and
// the next window starts after its warm-up ("w" counts only window time).
void restartModem() {
    Log.warn("no cloud connection for %lu min: restarting the modem (%ld s sleep)",
             secondsSince(lastOnline) / 60UL, (long)offlineCycleSleep.count());
    releaseLed();
    setRadarPower(false);
    SystemSleepConfiguration config;
    config.mode(SystemSleepMode::ULTRA_LOW_POWER).duration(offlineCycleSleep);
    Watchdog.refresh();
    System.sleep(config);
    Watchdog.refresh();
    lastModemRestart = stampNow();
    Particle.connect();
}

// A valid gauge reading below UPDATES_OFF_PCT. An unknown battery is not critical.
bool batteryCritical() {
    return batterySocPct >= 0 && batterySocPct < UPDATES_OFF_PCT;
}

Stamp stampNow() {
    Stamp s;
    s.ms = millis();
    s.rtc = Time.isValid() ? Time.now() : 0;
    return s;
}

unsigned long secondsSince(const Stamp &s) {
    if (s.rtc != 0 && Time.isValid()) {
        time_t d = Time.now() - s.rtc;
        return d > 0 ? (unsigned long)d : 0;
    }
    return (millis() - s.ms) / 1000UL;
}

// ---- Stay awake ------------------------------------------------------------
// Cloud function "awake": argument = minutes (0-120, more is capped; 0 ends it).
// Returns the minutes granted, -1 for a bad argument, -2 if the battery is
// critically low. While active the Boron runs normal-mode windows (radar on,
// 5-minute publishes, no sleep), so it can be reached for an update.
int awakeFunction(String arg) {
    const char *s = arg.c_str();
    char *end = nullptr;
    long minutes = strtol(s, &end, 10);
    if (end == s || *end != '\0' || minutes < 0) {
        return -1;
    }
    if (minutes > AWAKE_MAX_MIN) {
        minutes = AWAKE_MAX_MIN;
    }
    if (minutes > 0 && batteryCritical()) {
        return -2;
    }
    awakeRequested = minutes > 0;
    awakeStartMs = millis();
    awakeLengthMs = (unsigned long)minutes * 60000UL;
    Log.info("awake: %ld min", minutes);
    return (int)minutes;
}

bool stayAwakeActive() {
    if (awakeRequested && (millis() - awakeStartMs >= awakeLengthMs || batteryCritical())) {
        awakeRequested = false;
        Log.info("awake: ended");
    }
    return awakeRequested;
}

// ---- Status event ------------------------------------------------------------
// {"fw":3,"os":"6.4.1","rr":130,"rd":1,"cc":1,"rm":0,"b":87,"m":1}
bool publishStatus() {
    char buf[160];
    snprintf(buf, sizeof(buf), "{\"fw\":%d,\"os\":\"%s\",\"rr\":%d,\"rd\":%lu,\"cc\":%u,\"rm\":%u,\"b\":%d,\"m\":%u}",
             FIRMWARE_VERSION, System.version().c_str(), bootResetReason, (unsigned long)bootResetData,
             (unsigned)bootCrashes, recoveryMode ? (unsigned)health.recovery : 0u,
             batterySocPct < 0 ? -1 : (int)lroundf(batterySocPct), (unsigned)powerMode);
    Watchdog.refresh();
    bool ok = Particle.publish(STATUS_EVENT_NAME, buf, PRIVATE);
    Watchdog.refresh();
    Log.info("status %s: %s", ok ? "published" : "publish failed", buf);
    return ok;
}

// Once per boot, as soon as the cloud is connected. Retried after a failure, at
// most once a minute.
void publishStatusIfDue() {
    if (statusSent || !Particle.connected()) {
        return;
    }
    if (statusTries > 0 && millis() - lastStatusTryMs < STATUS_RETRY_MS) {
        return;
    }
    statusTries++;
    lastStatusTryMs = millis();
    statusSent = publishStatus();
}

// ---- Crash-loop protection ---------------------------------------------------
uint32_t healthCheckValue(const BootHealth &h) {
    uint32_t v = h.magic ^ 0xA5C3E10Fu;
    v = v * 31u + h.fw;
    v = v * 31u + h.crashes;
    v = v * 31u + h.recovery;
    v = v * 31u + h.offlineReset;
    return v;
}

void saveHealth() {
    health.check = healthCheckValue(health);
}

// Runs first in setup(). Counts panics and watchdog resets, and decides how to
// start. The count starts again for a new firmware version, after an update,
// when entering or leaving recovery mode, and after a healthy run (markHealthy()).
BootAction checkBootHealth() {
    if (!System.featureEnabled(FEATURE_RESET_INFO)) {
        System.enableFeature(FEATURE_RESET_INFO);      // saved in flash: written once
    }
    bootResetReason = System.resetReason();
    bootResetData = System.resetReasonData();

    if (health.magic != HEALTH_MAGIC || health.check != healthCheckValue(health) ||
        health.fw != FIRMWARE_VERSION || bootResetReason == RESET_REASON_UPDATE) {
        memset(&health, 0, sizeof(health));
        health.magic = HEALTH_MAGIC;
        health.fw = FIRMWARE_VERSION;
    }
    bool abnormal = bootResetReason == RESET_REASON_PANIC || bootResetReason == RESET_REASON_WATCHDOG;
    uint8_t wasRecovery = health.recovery;
    health.recovery = 0;
    if (abnormal && health.crashes < 255) {
        health.crashes++;
    }
    bootCrashes = health.crashes;

    BootAction action = BOOT_NORMAL;
    if (abnormal && wasRecovery == 1) {
        health.crashes = 0;                 // crashed in recovery mode: a longer one
        health.recovery = 2;
        action = BOOT_RECOVERY;
    }
    else if (abnormal && wasRecovery >= 2) {
        health.crashes = 0;                 // crashed in that too: a normal start, fresh tries
    }
    else if (health.crashes >= CRASH_LOOP_RESETS) {
        health.crashes = 0;                 // after recovery mode, fresh tries
        health.recovery = 1;
        action = BOOT_RECOVERY;
    }
    saveHealth();
    return action;
}

void markHealthy() {
    if (health.crashes != 0) {
        health.crashes = 0;
        saveHealth();
        Log.info("healthy run: crash count cleared");
    }
}

// Minimal mode after a crash loop: no radar, no fuel gauge, no surveys. Online
// with updates and restarts allowed, for recoveryTime (recoveryTimeLong the
// second time); then a normal restart.
void startRecoveryMode() {
    recoveryLengthMs = (unsigned long)(health.recovery >= 2 ? recoveryTimeLong : recoveryTime).count();
    Log.warn("crash loop: recovery mode %u for %lu min, waiting for a firmware update",
             (unsigned)health.recovery, recoveryLengthMs / 60000UL);
    recoveryMode = true;
    if (RADAR_POWER_PIN >= 0) {
        pinMode(RADAR_POWER_PIN, OUTPUT);
    }
    setRadarPower(false);
    System.enableUpdates();
    System.enableReset();
    Cellular.on();
    Particle.connect();
    state = STATE_RECOVERY;
    stateTime = millis();
}
