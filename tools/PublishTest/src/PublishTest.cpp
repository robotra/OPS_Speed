// PublishTest: minimal Boron firmware to check that events reach the Particle Cloud.
//
// No radar, no fuel gauge, no sleep. It connects, then publishes a "publish_test"
// event every PUBLISH_INTERVAL_MS and logs over USB serial whether the cloud
// acknowledged it. The RGB LED flashes green for an acknowledged publish and red
// for a failed one.
//
// What to look for:
//   - Serial log (particle serial monitor --follow):
//       "device id ..."        compare with the device you're looking at in the Console
//       "publish #N ok"        the cloud acknowledged the event
//       "publish #N FAILED"    connected, but the cloud didn't acknowledge it
//   - Particle Console > your device > Events: a "publish_test" event every 30 s.
//
// If the log says "ok" but the Console shows nothing, the Console is looking at a
// different device, or the device isn't claimed to (or in a product of) that account.

#include "Particle.h"

SYSTEM_MODE(SEMI_AUTOMATIC);

SerialLogHandler logHandler(LOG_LEVEL_WARN, {
    { "app", LOG_LEVEL_ALL },
    { "system", LOG_LEVEL_INFO },
});

const unsigned long PUBLISH_INTERVAL_MS = 30000;
const unsigned long STATUS_INTERVAL_MS = 10000;

// Also publish a sample speed_survey event (payload v2, marked "test":1) so the
// webhook and Node-RED flow can be checked end to end. Off by default so test
// data doesn't land in the survey records.
const bool PUBLISH_SAMPLE_SURVEY = false;

unsigned long lastPublishMs = 0;
unsigned long lastStatusMs = 0;
unsigned long connectStartMs = 0;
bool wasConnected = false;
uint32_t publishCount = 0;
uint32_t okCount = 0;

void flashLed(uint8_t r, uint8_t g, uint8_t b) {
    RGB.control(true);
    RGB.color(r, g, b);
    delay(300);
    RGB.control(false);
}

void logSignal() {
    CellularSignal sig = Cellular.RSSI();
    Log.info("cellular ready %d, cloud connected %d, signal %.0f%%, quality %.0f%%",
             Cellular.ready(), Particle.connected(), sig.getStrength(), sig.getQuality());
}

bool publishAndLog(const char *name, const char *data) {
    publishCount++;
    unsigned long t0 = millis();
    bool ok = Particle.publish(name, data);   // blocks until the cloud acknowledges or times out
    unsigned long dt = millis() - t0;
    if (ok) {
        okCount++;
        Log.info("publish #%lu ok in %lu ms: %s %s", (unsigned long)publishCount, dt, name, data);
    }
    else {
        Log.error("publish #%lu FAILED after %lu ms: %s %s", (unsigned long)publishCount, dt, name, data);
    }
    return ok;
}

void setup() {
    // Give a serial monitor time to attach so the first lines aren't lost.
    waitFor(Serial.isConnected, 10000);

    Log.info("PublishTest starting, Device OS %s", System.version().c_str());
    Log.info("device id %s", System.deviceID().c_str());

    Cellular.on();
    Particle.connect();
    connectStartMs = millis();
}

void loop() {
    unsigned long now = millis();
    bool connected = Particle.connected();

    if (connected && !wasConnected) {
        Log.info("cloud connected after %lu s; max event size %d bytes",
                 (now - connectStartMs) / 1000UL, Particle.maxEventDataSize());
        logSignal();
        lastPublishMs = now - PUBLISH_INTERVAL_MS;   // publish straight away
    }
    else if (!connected && wasConnected) {
        Log.warn("cloud disconnected");
        connectStartMs = now;
    }
    wasConnected = connected;

    if (now - lastStatusMs >= STATUS_INTERVAL_MS) {
        lastStatusMs = now;
        if (!connected) {
            Log.info("waiting for cloud, %lu s so far", (now - connectStartMs) / 1000UL);
            logSignal();
        }
    }

    if (connected && now - lastPublishMs >= PUBLISH_INTERVAL_MS) {
        lastPublishMs = now;

        CellularSignal sig = Cellular.RSSI();
        char data[160];
        snprintf(data, sizeof(data), "{\"n\":%lu,\"ok\":%lu,\"up\":%lu,\"sig\":%.0f,\"q\":%.0f,\"t\":%ld}",
                 (unsigned long)(publishCount + 1), (unsigned long)okCount, now / 1000UL,
                 sig.getStrength(), sig.getQuality(), Time.isValid() ? (long)Time.now() : 0L);
        bool ok = publishAndLog("publish_test", data);
        flashLed(ok ? 0 : 255, ok ? 255 : 0, 0);

        if (PUBLISH_SAMPLE_SURVEY && ok) {
            delay(1100);   // stay under one publish per second
            char survey[256];
            snprintf(survey, sizeof(survey),
                     "{\"v\":2,\"test\":1,\"t\":%ld,\"w\":300,\"m\":0,\"b\":-1,\"mv\":-1,\"q\":0,"
                     "\"in\":{\"n\":3,\"p50\":27,\"p85\":31,\"max\":33,\"h\":[0,0,0,0,0,2,1]},"
                     "\"out\":{\"n\":0}}",
                     Time.isValid() ? (long)Time.now() : 0L);
            publishAndLog("speed_survey", survey);
        }
    }
}
