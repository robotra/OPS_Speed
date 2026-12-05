// Stand-in for the Solar2S library (OPS_Particle/lib/Solar2S, upstream commit 5b1db5e).
//
// It copies the behaviour of the real library that the firmware depends on:
//   - begin() returns false if the gauge doesn't answer on I2C, or if its set-up fails.
//   - A gauge that has lost power (its POR flag is set) needs setting up again.
//     A failed set-up blocks for about 3 s (DNR and model-load timeouts).
//   - After a failed set-up, update() returns false (lastError() = ConfigPending)
//     and tries the set-up again at most every CONFIG_RETRY_MS.
// The test sets the battery level in g_soc (< 0 = gauge not answering) and
// faults in g_gauge, and reads the counters in g_gauge.
#pragma once
#include <cstdint>
#include <vector>
#include "Particle.h"

struct TwoWire {};
extern TwoWire Wire;

extern float g_soc;          // < 0 = gauge not answering on I2C
extern float g_packV;

struct FakeGauge {
    bool por = false;                  // gauge has lost power and needs set-up
    int setupFailures = 0;             // the next N set-up attempts fail
    unsigned long setupBlockMs = 3000; // how long a failed set-up blocks
    int readFailures = 0;              // the next N update() reads fail (I2C glitch)
    unsigned readFailEvery = 0;        // > 0: every Nth update() call fails

    // counters
    int beginCalls = 0;
    int updateCalls = 0;
    int failedUpdates = 0;
    std::vector<unsigned long> setupAttempts;   // millis() at the start of each set-up
};
extern FakeGauge g_gauge;

namespace Solar2SError {
constexpr uint16_t ConfigPending = 0x102;
}

struct Solar2SConfig { uint16_t cellCapacity_mAh = 3000; };
struct Solar2SReading { bool valid = false; float soc_pct = 0; float packVoltage_V = 0; };

class Solar2S {
 public:
    static constexpr uint32_t CONFIG_RETRY_MS = 10000;

    bool begin(TwoWire &wire, int, int, const Solar2SConfig &) {
        g_gauge.beginCalls++;
        wire_ = &wire;
        r_.valid = false;
        if (!answers()) { lastError_ = 2; return false; }
        return configureGauge(false);
    }

    bool update() {
        g_gauge.updateCalls++;
        bool ok = wire_ != nullptr && answers();
        if (!ok) lastError_ = 2;
        if (ok && g_gauge.por) {
            if (configFailed_ && millis() - lastConfigTryMs_ < CONFIG_RETRY_MS) {
                lastError_ = Solar2SError::ConfigPending;
                ok = false;
            }
            else {
                ok = configureGauge(true);
            }
        }
        if (ok && g_gauge.readFailures > 0) { g_gauge.readFailures--; lastError_ = 3; ok = false; }
        if (ok && g_gauge.readFailEvery > 0 && g_gauge.updateCalls % g_gauge.readFailEvery == 0) { lastError_ = 3; ok = false; }
        r_.valid = ok;
        if (!ok) { g_gauge.failedUpdates++; return false; }
        r_.soc_pct = g_soc;
        r_.packVoltage_V = g_packV;
        return true;
    }

    bool configureGauge(bool force) {
        if (!answers()) { lastError_ = 2; return false; }
        if (!g_gauge.por && !force) { configFailed_ = false; return true; }
        configFailed_ = true;
        lastConfigTryMs_ = millis();
        g_gauge.setupAttempts.push_back(millis());
        if (g_gauge.setupFailures > 0) {
            g_gauge.setupFailures--;
            g_ms += g_gauge.setupBlockMs;
            lastError_ = 0x101;   // Timeout
            return false;
        }
        g_gauge.por = false;
        configFailed_ = false;
        return true;
    }

    const Solar2SReading &reading() const { return r_; }
    float stateOfCharge() const { return r_.soc_pct; }
    float packVoltage() const { return r_.packVoltage_V; }
    uint16_t lastError() const { return lastError_; }
    void solarPowerDown() {}
    void solarWake() {}

 private:
    static bool answers() { return g_soc >= 0; }
    TwoWire *wire_ = nullptr;
    Solar2SReading r_;
    uint16_t lastError_ = 0;
    bool configFailed_ = false;
    unsigned long lastConfigTryMs_ = 0;
};
