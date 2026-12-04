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
//   If the gauge can't be read, the firmware uses low mode to protect the battery.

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
const std::chrono::seconds lowSleepTime = 5min;           // low mode: sleep between wakes
const std::chrono::milliseconds firmwareUpdateMaxTime = 2min;
const unsigned long BATTERY_CHECK_MS = 10000;             // normal mode: gauge read interval

// ---- Vehicle detection -----------------------------------------------------
// Readings less than VEHICLE_GAP_MS apart, in the same direction, are one vehicle.
const unsigned long VEHICLE_GAP_MS = 1000;
const float MIN_READING_MPH = 0.5f;                       // ignore readings below this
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

enum State {
    STATE_WAIT_CONNECTED = 0,
    STATE_RADAR_WARMUP,
    STATE_COLLECT,
    STATE_PUBLISH,
    STATE_SLEEP,
    STATE_FIRMWARE_UPDATE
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
bool batteryReady = false;
float batterySocPct = -1;     // -1 = unknown
int batteryPackMv = -1;

State state = STATE_WAIT_CONNECTED;
PowerMode powerMode = MODE_LOW;
bool powerModeKnown = false;
unsigned long stateTime = 0;
unsigned long lastBatteryCheckMs = 0;
bool firmwareUpdateInProgress = false;
bool radarOn = false;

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

// ============================================================================
// Setup
// ============================================================================
void setup() {
    Serial.begin(9600);
    waitFor(Serial.isConnected, 10000);
    Log.info("Boron speed survey started");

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

    System.on(firmware_update, firmwareUpdateHandler);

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
    switch (state) {
    case STATE_WAIT_CONNECTED:
        if (Particle.connected()) {
            Log.info("connected to the cloud in %lu ms", millis() - stateTime);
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
        if (!Particle.connected()) {
            Log.info("cloud not connected, keeping this window's counts for the next publish");
        }
        else if (publishSurvey()) {
            resetBatch();
        }
        else {
            Log.info("publish failed, keeping this window's counts for the next publish");
        }
        finishBatch();
        break;

    case STATE_SLEEP:
        if (firmwareUpdateInProgress) {
            Log.info("firmware update detected");
            state = STATE_FIRMWARE_UPDATE;
            stateTime = millis();
            break;
        }
        goToSleep();
        break;

    case STATE_FIRMWARE_UPDATE:
        if (!firmwareUpdateInProgress) {
            Log.info("firmware update completed");
            state = STATE_SLEEP;
        }
        else if (millis() - stateTime >= (unsigned long)firmwareUpdateMaxTime.count()) {
            Log.info("firmware update timed out");
            state = STATE_SLEEP;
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
    System.sleep(config);

    // Execution continues here after waking; RAM is kept in ULTRA_LOW_POWER.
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
    if (!batteryReady) {
        Solar2SConfig cfg;
        cfg.cellCapacity_mAh = CELL_CAPACITY_MAH;
        batteryReady = battery.begin(Wire, -1, -1, cfg);
        if (!batteryReady) {
            Log.warn("Solar 2S fuel gauge not responding on I2C 0x36");
        }
    }

    if (batteryReady && battery.update() && battery.reading().valid) {
        batterySocPct = battery.stateOfCharge();
        batteryPackMv = (int)lroundf(battery.packVoltage() * 1000.0f);
    }
    else {
        batterySocPct = -1;
        batteryPackMv = -1;
        batteryReady = false;    // try begin() again next time
    }
}

void updatePowerMode() {
    PowerMode previous = powerMode;

    if (BENCH_FORCE_NORMAL) {
        powerMode = MODE_NORMAL;
    }
    else if (batterySocPct < 0) {
        powerMode = MODE_LOW;                       // unknown: protect the battery
    }
    else if (!powerModeKnown) {
        powerMode = batterySocPct >= LOW_POWER_ENTER_PCT ? MODE_NORMAL : MODE_LOW;
    }
    else if (powerMode == MODE_NORMAL && batterySocPct < LOW_POWER_ENTER_PCT) {
        powerMode = MODE_LOW;
    }
    else if (powerMode == MODE_LOW && batterySocPct >= LOW_POWER_EXIT_PCT) {
        powerMode = MODE_NORMAL;
    }
    powerModeKnown = batterySocPct >= 0;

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
        else if (c != '\r' && bufferIndex < LINE_BUFFER_SIZE - 1) {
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
// JSON replies and command echoes.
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
    char *end = nullptr;
    float value = strtof(num, &end);
    if (end == num) {
        return false;
    }
    speedMph = value * factor;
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
    w.add("{\"v\":%u,\"t\":%lu,\"w\":%lu,\"m\":%u,\"b\":%d,\"mv\":%d,\"q\":%lu",
          PAYLOAD_VERSION,
          (unsigned long)batchStartTime(),
          listenedMs / 1000UL,
          (unsigned)powerMode,
          batterySocPct < 0 ? -1 : (int)lroundf(batterySocPct),
          batteryPackMv,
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

    bool ok = Particle.publish(EVENT_NAME, eventBuffer, PRIVATE);
    if (ok) {
        Log.info("published survey: %lu in, %lu out, %lu not counted, %s (%u bytes)",
                 (unsigned long)stats[DIR_IN].count, (unsigned long)stats[DIR_OUT].count,
                 (unsigned long)rejectedCount, withVehicles ? "with vehicle list" : "summary only",
                 (unsigned)strlen(eventBuffer));
    }
    return ok;
}

void firmwareUpdateHandler(system_event_t event, int param) {
    (void)event;
    // The firmware_update_* constants are unsigned (firmware_update_failed is
    // (unsigned)-1), so compare instead of switch: a switch on the int param is
    // a narrowing error in Device OS 6.x.
    unsigned p = (unsigned)param;
    if (p == (unsigned)firmware_update_begin) {
        firmwareUpdateInProgress = true;
    }
    else if (p == (unsigned)firmware_update_complete || p == (unsigned)firmware_update_failed) {
        firmwareUpdateInProgress = false;
    }
}
