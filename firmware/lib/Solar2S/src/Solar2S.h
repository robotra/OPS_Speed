// Solar2S.h
// -----------------------------------------------------------------------------
// ESP32 (Arduino) library for the "Solar 2S Charger + Fuel Gauge + 5V/2A" board.
//
// The board's brain for battery reporting is a MAX17261 fuel gauge on I2C
// (address 0x36). This library:
//   * sets the gauge up for this exact board (10 mΩ sense resistor, 2 cells,
//     1.54 A charger that stops at ~146 mA, 6.0 V cut-off) - you only tell it
//     your battery's capacity;
//   * gives you state of charge, voltage, current, mAh, time-to-empty/full,
//     temperature, cycle count and battery health in plain units;
//   * drives the ALRT pin (low battery, 1 % change, etc.) including waking an
//     ESP32 from deep sleep;
//   * backs up what the gauge has learned about your battery into the ESP32's
//     flash (NVS), so a battery swap or power loss doesn't reset its accuracy;
//   * (board rev with the INA226 solar monitor at 0x40) reports the solar
//     panel's voltage, current and power, energy harvested per day, peak power,
//     sun minutes, and estimates how much power your load is using.
//
// Quick start:
//     #include <Solar2S.h>
//     Solar2S battery;
//     void setup() {
//       Serial.begin(115200);
//       Solar2SConfig cfg;  cfg.cellCapacity_mAh = 3000;     // <- your battery
//       battery.begin(Wire, 21, 22, cfg);                     // SDA, SCL pins
//     }
//     void loop() {
//       battery.update();
//       Serial.printf("%.1f %%  %.2f V\n", battery.stateOfCharge(), battery.packVoltage());
//       delay(1000);
//     }
// -----------------------------------------------------------------------------
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "MAX17261_regs.h"

// ---------------------------------------------------------------------------
// Settings. The defaults match the board exactly as designed; the only one
// you MUST change is cellCapacity_mAh.
// ---------------------------------------------------------------------------
struct Solar2SConfig {
  uint16_t cellCapacity_mAh   = 3000;    // capacity of ONE cell (2S packs are labelled per cell)
  float    senseResistor_ohm  = 0.010f;  // R10 on the board
  uint8_t  cells              = 2;       // cells in series (hardware divider is built for 2)
  float    chargeTerm_mA      = 146.0f;  // CN3722 stops at 9.5 % of 1.54 A
  float    emptyVoltPerCell   = 3.00f;   // 0 % point = where the 5 V output turns off (6.0 V pack)
  float    recoveryVoltPerCell = 3.88f;  // ADI's recommended default
  float    chargeVoltPerCell  = 4.08f;   // board's nominal charge voltage (8.15 V / 2)
  uint8_t  i2cAddress         = max17261::I2C_ADDRESS;
  bool     backupLearnedData  = true;    // save learned battery data to ESP32 flash (NVS)
  uint32_t i2cClockHz         = 100000;  // 100 kHz is safe with the board's 4.7 kΩ pull-ups

  // ---- Solar monitor (INA226) ----
  bool     useSolarMonitor    = true;    // auto-detected; harmless if the chip isn't fitted
  uint8_t  solarAddress       = 0x40;    // A0 = A1 = GND on the board
  float    solarShunt_ohm     = 0.010f;  // R22
  float    chargerEfficiency  = 0.90f;   // used only for the load-power estimate
  float    mppPanelVoltage    = 17.9f;   // where the CN3722 holds the panel (17.47 V + D1 drop)
  float    sunThreshold_W     = 0.10f;   // above this the panel counts as "producing"
  uint32_t newDayDarkMinutes  = 180;     // this long without sun, then sun again = a new day
};

// Solar statistics (needs the INA226). Daily values are integrated by update(),
// so call update() regularly (every 1-10 s) while you want them counted.
struct Solar2SSolar {
  bool     present           = false;  // INA226 found at begin()
  float    panelVoltage_V    = 0;      // at the panel (after the shunt)
  float    panelCurrent_mA   = 0;      // into the charger
  float    panelPower_W      = 0;
  bool     producing         = false;  // power above sunThreshold_W
  bool     atMaxPowerPoint   = false;  // charger is holding the panel at its MPP (= sun-limited)
  float    todayEnergy_Wh    = 0;      // harvested since the start of today's sun
  float    todayPeakPower_W  = 0;
  float    todaySunMinutes   = 0;      // minutes with the panel producing
  float    yesterdayEnergy_Wh = 0;
  float    lifetimeEnergy_Wh = 0;      // kept in NVS (updated once per day)
  uint32_t days              = 0;      // day roll-overs seen
  float    batteryPower_W    = 0;      // + into the battery, - out of it
  float    loadPower_W       = 0;      // ESTIMATE of what the 5 V output + board draw
  bool     valid             = false;  // instantaneous fields are from a successful update
};

// What the battery is doing right now (derived from the averaged current).
enum class Solar2SState : uint8_t {
  Unknown,      // gauge not responding
  Charging,     // current flowing into the battery (sun is up)
  Discharging,  // load is drawing from the battery
  Idle,         // almost no current either way
  Full,         // charged and the charger has stopped
};

// Alert flags, returned by alerts(). Combine with & to test, e.g.
//   if (battery.alerts() & Solar2SAlert::SocLow) { ... }
namespace Solar2SAlert {
  constexpr uint16_t VoltageLow   = max17261::ST_VMN;
  constexpr uint16_t VoltageHigh  = max17261::ST_VMX;
  constexpr uint16_t SocLow       = max17261::ST_SMN;
  constexpr uint16_t SocHigh      = max17261::ST_SMX;
  constexpr uint16_t TempLow      = max17261::ST_TMN;
  constexpr uint16_t TempHigh     = max17261::ST_TMX;
  constexpr uint16_t DischargeHigh = max17261::ST_IMN;  // drawing more than setCurrentAlert()'s discharge limit
  constexpr uint16_t ChargeHigh    = max17261::ST_IMX;  // charging faster than the charge limit
  constexpr uint16_t SocChanged1  = max17261::ST_DSOCI; // 1 % step (if enabled)
  constexpr uint16_t PowerOnReset = max17261::ST_POR;   // gauge lost power (begin() handles this)
  // every threshold/1 % alert above. PowerOnReset is deliberately NOT included:
  // clearing it would hide the fact that the gauge needs configuring.
  constexpr uint16_t All          = 0x77C4;
}

// lastError() codes. 1-5 are the Wire library's own (2 = address NACK,
// 3 = data NACK, ...), 0xFF = the chip sent fewer bytes than asked for, and
// these mean the bus worked but the gauge didn't do what it was told:
namespace Solar2SError {
  constexpr uint16_t VerifyMismatch = 0x100;  // a setting read back different from what was written
  constexpr uint16_t Timeout        = 0x101;  // the gauge didn't finish power-up / model load in time
  constexpr uint16_t ConfigPending  = 0x102;  // set-up failed recently; update() retries every CONFIG_RETRY_MS
}

// A snapshot of everything, filled in by update().
struct Solar2SReading {
  bool     valid             = false;
  float    soc_pct           = 0;    // state of charge, 0-100 %
  float    packVoltage_V     = 0;    // whole pack (both cells)
  float    cellVoltage_V     = 0;    // average per cell
  float    current_mA        = 0;    // instantaneous, + = charging, - = discharging
  float    avgCurrent_mA     = 0;    // averaged (smoother, use this for display)
  float    remaining_mAh     = 0;    // charge left
  float    fullCapacity_mAh  = 0;    // what the gauge has learned a full charge holds
  int32_t  timeToEmpty_s     = -1;   // -1 = not discharging. Empty = 5 V output cut-off
  int32_t  timeToFull_s      = -1;   // -1 = not charging
  float    temperature_C     = 0;    // gauge die temperature (close to board temperature)
  float    cycles            = 0;    // equivalent full charge/discharge cycles
  float    health_pct        = 0;    // learned capacity vs. your cellCapacity_mAh
  Solar2SState state         = Solar2SState::Unknown;
  uint16_t alerts            = 0;    // Solar2SAlert flags
  uint32_t millisStamp       = 0;    // millis() when read
  Solar2SSolar solar;                // panel / energy statistics (if fitted)
};

class Solar2S {
 public:
  Solar2S() = default;

  // ---- Setup ---------------------------------------------------------------
  // Starts I2C on the given pins (ESP32 default 21/22; pass -1 to keep the
  // pins Wire was already started on) and configures the gauge if it has
  // just powered up. Returns false if the gauge doesn't answer OR its set-up
  // failed: check isConnected() to tell them apart. After a failed set-up,
  // update() retries it every CONFIG_RETRY_MS (and returns false until then).
  bool begin(TwoWire &wire = Wire, int sdaPin = -1, int sclPin = -1,
             const Solar2SConfig &config = Solar2SConfig());
  static constexpr uint32_t CONFIG_RETRY_MS = 10000;

  bool isConnected();                     // does 0x36 acknowledge?
  bool configureGauge(bool force = false);// (re)load the battery model; begin() calls this
  bool gaugeWasReset();                   // true if the gauge has lost power since configure

  // ---- Reading -------------------------------------------------------------
  // update() reads everything in one go (~15 I2C reads, about 3 ms at 100 kHz)
  // and also handles the periodic learned-data backup. Call it every second or so.
  bool update();
  const Solar2SReading &reading() const { return _r; }

  float   stateOfCharge()       const { return _r.soc_pct; }
  float   packVoltage()         const { return _r.packVoltage_V; }
  float   cellVoltage()         const { return _r.cellVoltage_V; }
  float   current_mA()          const { return _r.current_mA; }
  float   averageCurrent_mA()   const { return _r.avgCurrent_mA; }
  float   remaining_mAh()       const { return _r.remaining_mAh; }
  float   fullCapacity_mAh()    const { return _r.fullCapacity_mAh; }
  int32_t timeToEmpty_s()       const { return _r.timeToEmpty_s; }
  int32_t timeToFull_s()        const { return _r.timeToFull_s; }
  float   temperature_C()       const { return _r.temperature_C; }
  float   cycles()              const { return _r.cycles; }
  float   health_pct()          const { return _r.health_pct; }
  Solar2SState state()          const { return _r.state; }
  bool    isCharging()          const { return _r.state == Solar2SState::Charging; }

  // Is the board's 5 V output on? It switches off below 6.02 V and back on
  // above 6.55 V (hardware, not software); this mirrors that hysteresis.
  bool    outputLikelyOn();

  // ---- Solar (INA226) -----------------------------------------------------
  bool  solarPresent()          const { return _r.solar.present; }
  const Solar2SSolar &solar()   const { return _r.solar; }
  float panelVoltage()          const { return _r.solar.panelVoltage_V; }
  float panelCurrent_mA()       const { return _r.solar.panelCurrent_mA; }
  float panelPower_W()          const { return _r.solar.panelPower_W; }
  float solarEnergyToday_Wh()   const { return _r.solar.todayEnergy_Wh; }
  float solarPeakToday_W()      const { return _r.solar.todayPeakPower_W; }
  float sunMinutesToday()       const { return _r.solar.todaySunMinutes; }
  float loadPower_W()           const { return _r.solar.loadPower_W; }
  void  startNewDay();                     // force a daily roll-over (e.g. at midnight from NTP)
  // The INA226 draws ~0.33 mA while measuring. Put it to sleep (~2 µA) before
  // ESP32 deep sleep; begin() or solarWake() starts it again. update() also
  // does this automatically just before the 5 V cut-off (pack < 6.10 V) and
  // wakes it again above 6.35 V, so a flat battery isn't drained further.
  void  solarPowerDown();
  void  solarWake();
  bool  solarAsleep() const { return _solarAsleep; }
  // For deep-sleep projects: keep this struct in RTC memory and hand it back
  // after waking, so the daily totals survive (energy is only counted while awake).
  void  restoreSolarStats(const Solar2SSolar &s);

  static const char *stateName(Solar2SState s);
  // Formats seconds as "3h 25m" (or "--" for -1) into buf; returns buf.
  static char *formatDuration(int32_t seconds, char *buf, size_t len);

  // Lifetime min/max seen by the gauge (pack volts), handy for debugging.
  bool minMaxPackVoltage(float &minV, float &maxV);

  // ---- Alerts (ALRT pin = J4 pin 6, active LOW, pulled up on the board) -----
  // Any threshold you don't care about can be left at its "disabled" default.
  void setSocAlert(float lowPct, float highPct = 255);          // e.g. (20) -> alert below 20 %
  void setVoltageAlert(float lowPackV, float highPackV = 10.2f);// pack volts
  void setTemperatureAlert(int8_t lowC, int8_t highC);
  void setCurrentAlert(float maxDischarge_mA, float maxCharge_mA); // e.g. (1900, 1700); 40 mA steps
  void disableAllAlertThresholds();
  void enableSocChangeAlert(bool on);      // ALRT on every 1 % step
  void enableAlertPin(bool on);            // master enable for the ALRT pin
  uint16_t alerts();                       // read Solar2SAlert flags from the gauge
  void clearAlerts(uint16_t which = Solar2SAlert::All);

  // Call the given function (from an interrupt, so keep it tiny - set a flag)
  // whenever ALRT goes low. The pin must be wired to J4 pin 6.
  void attachAlertInterrupt(int pin, void (*isr)());

  // ---- Learned-data backup (ESP32 NVS) -------------------------------------
  bool saveLearnedData();                  // also done automatically by update()
  bool restoreLearnedData();               // done automatically by begin() after a gauge reset
  void eraseLearnedData();                 // forget the backup (e.g. new battery!)

  // ---- Raw register access for the curious ---------------------------------
  bool     readRegister(uint8_t reg, uint16_t &value);
  uint16_t readRegister(uint8_t reg);      // 0xFFFF on error
  bool     writeRegister(uint8_t reg, uint16_t value);
  bool     writeAndVerify(uint8_t reg, uint16_t value, uint8_t tries = 3);
  bool     readSolarRegister(uint8_t reg, uint16_t &value);    // INA226 (MSB first)
  bool     writeSolarRegister(uint8_t reg, uint16_t value);

  const Solar2SConfig &config() const { return _cfg; }
  uint16_t lastError() const { return _lastError; }   // 0 = ok; Wire code or Solar2SError

  // ---- Unit conversion helpers (public so you can use them with raw reads) -
  float    capacityToMah(uint16_t raw) const;
  uint16_t mahToCapacity(float mAh) const;
  float    currentToMa(int16_t raw) const;
  uint16_t maToCurrent(float mA) const;

 private:
  TwoWire      *_wire = nullptr;
  Solar2SConfig _cfg;
  Solar2SReading _r;
  uint16_t _lastError = 0;
  bool     _outputOn = true;
  int8_t   _lastCycleBit6 = -1;   // to detect the "save learned data" trigger
  bool     _configFailed = false; // last set-up attempt didn't finish
  uint32_t _lastConfigTryMs = 0;  // when it was made (retry throttle)

  uint32_t _lastSolarMs = 0;      // for energy integration
  float    _darkMinutes = 0;      // for day roll-over detection
  float    _lastPanelPower = 0;   // previous sample, for trapezoidal integration
  bool     _solarAsleep = false;

  bool beginSolar();
  void invalidateSolarReading();
  void updateSolar(uint32_t now);
  bool waitForGaugeBitsToClear(uint8_t reg, uint16_t mask, uint32_t timeoutMs);
  void delayMs(uint32_t ms);
};
