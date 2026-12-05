// Solar2S.cpp - see Solar2S.h for the overview.
//
// The configuration sequence follows Analog Devices' "ModelGauge m5 Host Side
// Software Implementation Guide" (UG6595), Option 1 "EZ Config":
//   Step 0  check Status.POR           -> gauge lost power? then configure
//   Step 1  wait for FStat.DNR = 0     -> gauge finished its own start-up
//   Step 2  leave hibernate, write DesignCap / IChgTerm / VEmpty,
//           write ModelCfg with Refresh=1, wait for Refresh to clear,
//           restore hibernate settings
//   Step 3  clear Status.POR
//   Step 3.4 save learned parameters whenever Cycles bit 6 toggles (every 64 %)

#include "Solar2S.h"

#if defined(ESP32)
#include <Preferences.h>
#define SOLAR2S_HAS_NVS 1
#else
#define SOLAR2S_HAS_NVS 0
#endif

using namespace max17261;

// INA226 (TI) registers - datasheet: 16-bit, transferred MSB first
namespace ina226 {
constexpr uint8_t CONFIG = 0x00, SHUNT = 0x01, BUS = 0x02, CALIB = 0x05, MFG_ID = 0xFE;
constexpr uint16_t TI_ID = 0x5449;                 // "TI"
constexpr float SHUNT_V_PER_LSB = 2.5e-6f;         // 2.5 µV
constexpr float BUS_V_PER_LSB   = 1.25e-3f;        // 1.25 mV
// AVG = 64 (011), VBUSCT = VSHCT = 1.1 ms (100), MODE = shunt+bus continuous (111)
// -> a fresh, well-averaged reading every ~141 ms that smooths the charger's 300 kHz ripple
constexpr uint16_t CONFIG_VALUE = (0b011 << 9) | (0b100 << 6) | (0b100 << 3) | 0b111;  // 0x0727
}

namespace {
constexpr const char *NVS_NAMESPACE = "solar2s";
constexpr uint8_t     NVS_VERSION   = 1;

// clamp a float to an integer range and round to nearest
int clampRound(float v, int lo, int hi) {
  int x = (int)(v >= 0 ? v + 0.5f : v - 0.5f);
  return x < lo ? lo : (x > hi ? hi : x);
}
}  // namespace

// ============================================================================
// Unit conversions
// ============================================================================
float Solar2S::capacityToMah(uint16_t raw) const {
  // capacity LSB = 5.0 µVh / Rsense  -> with 10 mΩ that's 0.5 mAh
  return raw * (CAP_VH_PER_LSB / _cfg.senseResistor_ohm) * 1000.0f;
}
uint16_t Solar2S::mahToCapacity(float mAh) const {
  return (uint16_t)clampRound(mAh / ((CAP_VH_PER_LSB / _cfg.senseResistor_ohm) * 1000.0f), 0, 0xFFFF);
}
float Solar2S::currentToMa(int16_t raw) const {
  // current LSB = 1.5625 µV / Rsense -> with 10 mΩ that's 0.15625 mA
  return raw * (CUR_V_PER_LSB / _cfg.senseResistor_ohm) * 1000.0f;
}
uint16_t Solar2S::maToCurrent(float mA) const {
  return (uint16_t)(int16_t)clampRound(mA / ((CUR_V_PER_LSB / _cfg.senseResistor_ohm) * 1000.0f), -32768, 32767);
}

// ============================================================================
// Low-level I2C (the MAX17261 uses 16-bit little-endian registers)
// ============================================================================
bool Solar2S::readRegister(uint8_t reg, uint16_t &value) {
  if (!_wire) return false;
  _wire->beginTransmission(_cfg.i2cAddress);
  _wire->write(reg);
  uint8_t err = _wire->endTransmission(false);      // repeated START, no STOP
  if (err) { _lastError = err; return false; }
  if (_wire->requestFrom((int)_cfg.i2cAddress, 2) != 2) { _lastError = 0xFF; return false; }
  uint16_t lo = (uint8_t)_wire->read();
  uint16_t hi = (uint8_t)_wire->read();
  value = (hi << 8) | lo;
  _lastError = 0;
  return true;
}

uint16_t Solar2S::readRegister(uint8_t reg) {
  uint16_t v;
  return readRegister(reg, v) ? v : 0xFFFF;
}

bool Solar2S::writeRegister(uint8_t reg, uint16_t value) {
  if (!_wire) return false;
  _wire->beginTransmission(_cfg.i2cAddress);
  _wire->write(reg);
  _wire->write((uint8_t)(value & 0xFF));            // low byte first
  _wire->write((uint8_t)(value >> 8));
  uint8_t err = _wire->endTransmission();
  _lastError = err;
  return err == 0;
}

// INA226 sends the high byte first (the opposite of the MAX17261)
bool Solar2S::readSolarRegister(uint8_t reg, uint16_t &value) {
  if (!_wire) return false;
  _wire->beginTransmission(_cfg.solarAddress);
  _wire->write(reg);
  if (_wire->endTransmission(false)) return false;
  if (_wire->requestFrom((int)_cfg.solarAddress, 2) != 2) return false;
  uint16_t hi = (uint8_t)_wire->read();
  uint16_t lo = (uint8_t)_wire->read();
  value = (hi << 8) | lo;
  return true;
}

bool Solar2S::writeSolarRegister(uint8_t reg, uint16_t value) {
  if (!_wire) return false;
  _wire->beginTransmission(_cfg.solarAddress);
  _wire->write(reg);
  _wire->write((uint8_t)(value >> 8));
  _wire->write((uint8_t)(value & 0xFF));
  return _wire->endTransmission() == 0;
}

bool Solar2S::writeAndVerify(uint8_t reg, uint16_t value, uint8_t tries) {
  // ADI recommends read-back verification for configuration registers
  for (uint8_t i = 0; i < tries; i++) {
    if (!writeRegister(reg, value)) continue;
    delayMs(1);
    uint16_t back;
    if (readRegister(reg, back) && back == value) return true;
  }
  // The last attempt's error is in _lastError; 0 there means the bus worked
  // and the value just didn't stick.
  if (_lastError == 0) _lastError = Solar2SError::VerifyMismatch;
  return false;
}

void Solar2S::delayMs(uint32_t ms) { delay(ms); }

// ============================================================================
// Setup
// ============================================================================
bool Solar2S::begin(TwoWire &wire, int sdaPin, int sclPin, const Solar2SConfig &config) {
  _wire = &wire;
  _cfg  = config;
  _r.valid = false;
  _r.solar = Solar2SSolar();
  invalidateSolarReading();
#if defined(ESP32)
  if (sdaPin >= 0 && sclPin >= 0) wire.begin(sdaPin, sclPin);
  else                            wire.begin();
#else
  (void)sdaPin; (void)sclPin;
  wire.begin();
#endif
  wire.setClock(_cfg.i2cClockHz);

  if (!isConnected()) return false;
  bool ok = configureGauge(false);
  beginSolar();          // optional chip: absence is not an error
  return ok;
}

bool Solar2S::beginSolar() {
  _solarAsleep = false;
  if (!_cfg.useSolarMonitor) return false;
  uint16_t id;
  if (!readSolarRegister(ina226::MFG_ID, id) || id != ina226::TI_ID) return false;
  if (!writeSolarRegister(ina226::CONFIG, ina226::CONFIG_VALUE)) return false;
  // Calibration only matters for the chip's own Current/Power registers (we
  // compute from shunt & bus voltage ourselves), but set it sensibly anyway:
  // CAL = 0.00512 / (Current_LSB x Rshunt) with Current_LSB = 0.1 mA
  writeSolarRegister(ina226::CALIB, (uint16_t)clampRound(0.00512f / (1e-4f * _cfg.solarShunt_ohm), 1, 0x7FFF));
#if SOLAR2S_HAS_NVS
  Preferences p;
  if (p.begin(NVS_NAMESPACE, true)) {
    _r.solar.lifetimeEnergy_Wh = p.getFloat("lifeWh", 0.0f);
    _r.solar.days = p.getUInt("days", 0);
    p.end();
  }
#endif
  _r.solar.present = true;
  _darkMinutes = 0;
  return true;
}

bool Solar2S::isConnected() {
  if (!_wire) return false;
  _wire->beginTransmission(_cfg.i2cAddress);
  _lastError = _wire->endTransmission();
  return _lastError == 0;
}

bool Solar2S::gaugeWasReset() {
  uint16_t st;
  return readRegister(max17261::STATUS, st) && (st & ST_POR);
}

bool Solar2S::waitForGaugeBitsToClear(uint8_t reg, uint16_t mask, uint32_t timeoutMs) {
  const uint32_t start = millis();
  uint16_t value;
  while (readRegister(reg, value)) {
    if (!(value & mask)) return true;
    if (millis() - start >= timeoutMs) { _lastError = Solar2SError::Timeout; return false; }
    delayMs(10);
  }
  return false;   // read failed: _lastError holds the Wire error
}

bool Solar2S::configureGauge(bool force) {
  uint16_t status;
  if (!readRegister(max17261::STATUS, status)) return false;

  // Step 0: if the gauge has been running since we last configured it, its
  // model is intact - nothing to do (this keeps everything it has learned).
  if (!(status & ST_POR) && !force) { _configFailed = false; return true; }

  // Until this attempt finishes, count it as failed (update() then waits
  // CONFIG_RETRY_MS before the next try instead of blocking on every call).
  _configFailed = true;
  _lastConfigTryMs = millis();

  // Step 1: wait until the gauge has finished its own power-up (DNR = 0)
  if (!waitForGaugeBitsToClear(FSTAT, 0x0001, 1000)) return false;

  // Step 2: leave hibernate so writes take effect immediately
  uint16_t hibcfg;
  if (!readRegister(HIBCFG, hibcfg)) return false;
  const bool awake = writeRegister(COMMAND, 0x0090) && writeRegister(HIBCFG, 0x0000);
  const bool commandCleared = writeRegister(COMMAND, 0x0000);

  // The three "EZ" numbers - everything the gauge needs to know about the battery
  uint16_t designCap = mahToCapacity(_cfg.cellCapacity_mAh);
  uint16_t ichgTerm  = maToCurrent(_cfg.chargeTerm_mA);
  // VEmpty: bits 15..7 = empty voltage in 10 mV steps, bits 6..0 = recovery voltage in 40 mV steps
  uint16_t vEmpty = (uint16_t)(clampRound(_cfg.emptyVoltPerCell / 0.010f, 0, 511) << 7) |
                    (uint16_t)clampRound(_cfg.recoveryVoltPerCell / 0.040f, 0, 127);
  // ModelCfg.Refresh loads the model. VChg is for cells charged above 4.275 V.
  const uint16_t model = _cfg.chargeVoltPerCell > 4.275f ? 0x8400 : 0x8000;
  const bool loaded = awake && commandCleared && writeAndVerify(DESIGNCAP, designCap) &&
                      writeAndVerify(ICHGTERM, ichgTerm) && writeAndVerify(VEMPTY, vEmpty) &&
                      writeRegister(MODELCFG, model) && waitForGaugeBitsToClear(MODELCFG, 0x8000, 2000);
  const uint16_t loadError = _lastError;
  const bool hibernateRestored = writeRegister(HIBCFG, hibcfg);
  if (!loaded) {
    if (loadError) _lastError = loadError;
    return false;
  }
  if (!hibernateRestored) return false;

  // Board-specific: there is no thermistor (TH is tied to the 3.3 V rail), so
  // use the gauge's internal temperature sensor and switch the thermistor bias off.
  uint16_t cfg;
  if (!readRegister(CONFIG, cfg) || !writeAndVerify(CONFIG, cfg & ~(CFG_TSEL | CFG_ETHRM))) return false;

  // Put back what the gauge had learned about this battery, if we saved it
  if (_cfg.backupLearnedData) restoreLearnedData();

  // Step 3: clear POR (and the battery insert/remove flags, which are
  // meaningless without a thermistor) so we know configuration succeeded.
  // Only POR is checked afterwards: the alert bits are live and may change
  // between the write and the read-back, which is not a failure.
  if (!readRegister(max17261::STATUS, status) ||
      !writeRegister(max17261::STATUS, status & ~(ST_POR | ST_BI | ST_BR))) return false;
  delayMs(1);
  if (!readRegister(max17261::STATUS, status)) return false;
  if (status & ST_POR) { _lastError = Solar2SError::VerifyMismatch; return false; }
  _lastCycleBit6 = -1;
  _configFailed = false;
  return true;
}

// ============================================================================
// Reading
// ============================================================================
bool Solar2S::update() {
  Solar2SReading r;
  uint16_t st, soc, vcell, avgv, cur, avgcur, rep, full, tte, ttf, temp, cyc, age;

  bool ok = readRegister(max17261::STATUS, st);
  if (ok && (st & ST_POR)) {
    // The gauge lost power (battery unplugged?) - set it up again. After a
    // failed attempt, wait CONFIG_RETRY_MS: a set-up can block for ~3 s.
    if (_configFailed && millis() - _lastConfigTryMs < CONFIG_RETRY_MS) {
      _lastError = Solar2SError::ConfigPending;
      ok = false;
    } else {
      ok = configureGauge(true) && readRegister(max17261::STATUS, st);
    }
  }
  ok = ok && readRegister(REPSOC, soc) && readRegister(VCELL, vcell) &&
       readRegister(AVGVCELL, avgv) && readRegister(CURRENT, cur) &&
       readRegister(AVGCURRENT, avgcur) && readRegister(REPCAP, rep) &&
       readRegister(FULLCAPREP, full) && readRegister(TTE, tte) &&
       readRegister(TTF, ttf) && readRegister(TEMP, temp) &&
       readRegister(CYCLES, cyc) && readRegister(AGE, age);
  if (!ok) {
    _r.valid = false;
    _r.state = Solar2SState::Unknown;
    invalidateSolarReading();
    return false;
  }
  (void)vcell;

  r.valid            = true;
  r.millisStamp      = millis();
  r.soc_pct          = soc * PERCENT_PER_LSB;
  if (r.soc_pct > 100.0f) r.soc_pct = 100.0f;
  // VCell already reads PER CELL thanks to the board's CELLX divider
  r.cellVoltage_V    = avgv * VCELL_V_PER_LSB;
  r.packVoltage_V    = r.cellVoltage_V * _cfg.cells;
  r.current_mA       = currentToMa((int16_t)cur);
  r.avgCurrent_mA    = currentToMa((int16_t)avgcur);
  r.remaining_mAh    = capacityToMah(rep);
  r.fullCapacity_mAh = capacityToMah(full);
  r.timeToEmpty_s    = (tte == TIME_INVALID) ? -1 : (int32_t)(tte * TIME_S_PER_LSB);
  r.timeToFull_s     = (ttf == TIME_INVALID) ? -1 : (int32_t)(ttf * TIME_S_PER_LSB);
  r.temperature_C    = (int16_t)temp * TEMP_C_PER_LSB;
  r.cycles           = cyc * CYCLES_PER_LSB;
  r.health_pct       = age * PERCENT_PER_LSB;
  r.alerts           = st & (Solar2SAlert::All | ST_POR);

  // What is the battery doing? (+ current = charging)
  if (r.avgCurrent_mA > _cfg.chargeTerm_mA * 0.5f)      r.state = Solar2SState::Charging;
  else if (r.soc_pct >= 99.0f && r.avgCurrent_mA > -_cfg.chargeTerm_mA)
                                                        r.state = Solar2SState::Full;
  else if (r.avgCurrent_mA < -20.0f)                    r.state = Solar2SState::Discharging;
  else                                                  r.state = Solar2SState::Idle;
  // The time estimates only make sense in one direction at a time
  if (r.state != Solar2SState::Discharging) r.timeToEmpty_s = -1;
  if (r.state != Solar2SState::Charging)    r.timeToFull_s  = -1;

  r.solar = _r.solar;               // solar statistics carry over between updates
  _r = r;
  updateSolar(r.millisStamp);

  // ADI: save learned data every time Cycles bit 6 toggles (every 64 % of throughput)
  int8_t bit6 = (cyc >> 6) & 1;
  if (_lastCycleBit6 >= 0 && bit6 != _lastCycleBit6 && _cfg.backupLearnedData) saveLearnedData();
  _lastCycleBit6 = bit6;

  outputLikelyOn();  // keep the hysteresis state current
  return true;
}

// ============================================================================
// Solar statistics (INA226)
// ============================================================================
void Solar2S::solarPowerDown() {
  if (!_r.solar.present) return;
  if (writeSolarRegister(ina226::CONFIG, ina226::CONFIG_VALUE & ~0x0007)) _solarAsleep = true;
  invalidateSolarReading();
}

void Solar2S::solarWake() {
  if (!_r.solar.present) return;
  if (writeSolarRegister(ina226::CONFIG, ina226::CONFIG_VALUE)) _solarAsleep = false;
}

void Solar2S::invalidateSolarReading() {
  Solar2SSolar &s = _r.solar;
  s.valid = s.producing = s.atMaxPowerPoint = false;
  s.panelVoltage_V = s.panelCurrent_mA = s.panelPower_W = 0;
  s.batteryPower_W = s.loadPower_W = 0;
  _lastSolarMs = 0;
  _lastPanelPower = 0;
}

void Solar2S::updateSolar(uint32_t now) {
  Solar2SSolar &s = _r.solar;
  if (!s.present) return;
  // Battery almost flat: the 5 V output (and probably this ESP32) is about to
  // switch off, so don't leave the INA226 measuring on a nearly empty pack.
  if (!_solarAsleep && _r.packVoltage_V > 0 && _r.packVoltage_V < 6.10f) { solarPowerDown(); }
  else if (_solarAsleep && _r.packVoltage_V > 6.35f)                       { solarWake(); }
  uint16_t shunt, bus;
  if (_solarAsleep || !readSolarRegister(ina226::SHUNT, shunt) || !readSolarRegister(ina226::BUS, bus)) {
    invalidateSolarReading();
    return;
  }

  s.valid = true;
  s.panelVoltage_V  = bus * ina226::BUS_V_PER_LSB;
  s.panelCurrent_mA = (int16_t)shunt * ina226::SHUNT_V_PER_LSB / _cfg.solarShunt_ohm * 1000.0f;
  float p = s.panelVoltage_V * s.panelCurrent_mA / 1000.0f;
  s.panelPower_W    = p > 0 ? p : 0;            // D1 blocks reverse flow; ignore noise below zero
  s.producing       = s.panelPower_W > _cfg.sunThreshold_W;
  s.atMaxPowerPoint = s.producing && fabsf(s.panelVoltage_V - _cfg.mppPanelVoltage) < 0.7f;

  // Battery power (+ = charging) and the load estimate:
  //   power reaching the battery node = solar x charger efficiency
  //   load = that - what actually went into the battery
  s.batteryPower_W = _r.packVoltage_V * _r.avgCurrent_mA / 1000.0f;
  float load = s.panelPower_W * _cfg.chargerEfficiency - s.batteryPower_W;
  s.loadPower_W = load > 0 ? load : 0;

  // Integrate energy & time. Gaps longer than 60 s (update() not called) are
  // skipped rather than guessed.
  if (_lastSolarMs != 0) {
    float dt_s = (uint32_t)(now - _lastSolarMs) / 1000.0f;
    if (dt_s > 0 && dt_s <= 60.0f) {
      float dt_min = dt_s / 60.0f;
      if (s.producing) {
        // new day? (sun after a long dark spell)
        if (_darkMinutes >= _cfg.newDayDarkMinutes && (s.todayEnergy_Wh > 0 || s.todaySunMinutes > 0))
          startNewDay();
        _darkMinutes = 0;
        // trapezoid: average of this and the previous sample over the interval
        s.todayEnergy_Wh  += (s.panelPower_W + _lastPanelPower) * 0.5f * dt_s / 3600.0f;
        s.todaySunMinutes += dt_min;
      } else {
        _darkMinutes += dt_min;
      }
    }
  }
  _lastSolarMs = now ? now : 1;
  _lastPanelPower = s.panelPower_W;
  if (s.panelPower_W > s.todayPeakPower_W) s.todayPeakPower_W = s.panelPower_W;
}

void Solar2S::startNewDay() {
  Solar2SSolar &s = _r.solar;
  s.lifetimeEnergy_Wh += s.todayEnergy_Wh;
  s.yesterdayEnergy_Wh = s.todayEnergy_Wh;
  s.todayEnergy_Wh = 0;
  s.todayPeakPower_W = 0;
  s.todaySunMinutes = 0;
  s.days++;
  _darkMinutes = 0;
#if SOLAR2S_HAS_NVS
  Preferences p;                      // once a day -> negligible flash wear
  if (p.begin(NVS_NAMESPACE, false)) {
    p.putFloat("lifeWh", s.lifetimeEnergy_Wh);
    p.putUInt("days", s.days);
    p.end();
  }
#endif
}

void Solar2S::restoreSolarStats(const Solar2SSolar &saved) {
  bool present = _r.solar.present;
  _r.solar = saved;
  _r.solar.present = present;
  invalidateSolarReading();
}

bool Solar2S::outputLikelyOn() {
  // Mirrors the LMR33620 EN divider: off below 6.02 V, on again above 6.55 V
  if (!_r.valid) return _outputOn;
  if (_outputOn && _r.packVoltage_V < 6.02f)       _outputOn = false;
  else if (!_outputOn && _r.packVoltage_V > 6.55f) _outputOn = true;
  return _outputOn;
}

bool Solar2S::minMaxPackVoltage(float &minV, float &maxV) {
  uint16_t mm;
  if (!readRegister(MAXMINVOLT, mm)) return false;
  maxV = (mm >> 8) * VALRT_V_PER_LSB * _cfg.cells;     // 20 mV per LSB, per cell
  minV = (mm & 0xFF) * VALRT_V_PER_LSB * _cfg.cells;
  return true;
}

const char *Solar2S::stateName(Solar2SState s) {
  switch (s) {
    case Solar2SState::Charging:    return "charging";
    case Solar2SState::Discharging: return "discharging";
    case Solar2SState::Idle:        return "idle";
    case Solar2SState::Full:        return "full";
    default:                        return "unknown";
  }
}

char *Solar2S::formatDuration(int32_t seconds, char *buf, size_t len) {
  if (seconds < 0) { snprintf(buf, len, "--"); return buf; }
  int32_t m = seconds / 60;
  if (m >= 60 * 24) snprintf(buf, len, "%ldd %ldh", (long)(m / 1440), (long)((m % 1440) / 60));
  else              snprintf(buf, len, "%ldh %02ldm", (long)(m / 60), (long)(m % 60));
  return buf;
}

// ============================================================================
// Alerts
// ============================================================================
void Solar2S::setSocAlert(float lowPct, float highPct) {
  // SAlrtTh: [15:8] = max %, [7:0] = min %. 0xFF / 0x00 = disabled.
  uint16_t v = (uint16_t)(clampRound(highPct, 0, 255) << 8) | (uint16_t)clampRound(lowPct, 0, 255);
  writeRegister(SALRTTH, v);
}

void Solar2S::setVoltageAlert(float lowPackV, float highPackV) {
  // VAlrtTh compares against VCell, which is per cell, in 20 mV steps
  float n = _cfg.cells ? _cfg.cells : 1;
  uint16_t v = (uint16_t)(clampRound(highPackV / n / VALRT_V_PER_LSB, 0, 255) << 8) |
               (uint16_t)clampRound(lowPackV / n / VALRT_V_PER_LSB, 0, 255);
  writeRegister(VALRTTH, v);
}

void Solar2S::setTemperatureAlert(int8_t lowC, int8_t highC) {
  writeRegister(TALRTTH, (uint16_t)((uint8_t)highC << 8) | (uint8_t)lowC);
}

void Solar2S::setCurrentAlert(float maxDischarge_mA, float maxCharge_mA) {
  // IAlrtTh: signed bytes, LSB = 0.4 mV / Rsense (40 mA with 10 mΩ).
  // Discharge current is negative in the gauge, so the "min" byte gets -limit.
  float lsb_mA = IALRT_V_PER_LSB / _cfg.senseResistor_ohm * 1000.0f;
  int8_t imin = (int8_t)clampRound(-maxDischarge_mA / lsb_mA, -128, 127);
  int8_t imax = (int8_t)clampRound(maxCharge_mA / lsb_mA, -128, 127);
  writeRegister(IALRTTH, (uint16_t)((uint8_t)imax << 8) | (uint8_t)imin);
}

void Solar2S::disableAllAlertThresholds() {
  writeRegister(VALRTTH, 0xFF00);   // datasheet reset values = disabled
  writeRegister(TALRTTH, 0x7F80);
  writeRegister(SALRTTH, 0xFF00);
  writeRegister(IALRTTH, 0x7F80);
}

void Solar2S::enableSocChangeAlert(bool on) {
  uint16_t c2 = readRegister(CONFIG2);
  if (c2 == 0xFFFF) return;
  c2 = on ? (c2 | CFG2_DSOCEN) : (c2 & ~(uint16_t)CFG2_DSOCEN);
  writeRegister(CONFIG2, c2);
}

void Solar2S::enableAlertPin(bool on) {
  uint16_t c = readRegister(CONFIG);
  if (c == 0xFFFF) return;
  c = on ? (c | CFG_AEN) : (c & ~(uint16_t)CFG_AEN);
  writeRegister(CONFIG, c);
}

uint16_t Solar2S::alerts() {
  uint16_t st;
  if (!readRegister(max17261::STATUS, st)) return 0;
  return st & (Solar2SAlert::All | ST_POR);
}

void Solar2S::clearAlerts(uint16_t which) {
  uint16_t st;
  if (!readRegister(max17261::STATUS, st)) return;
  writeRegister(max17261::STATUS, st & ~which);
}

void Solar2S::attachAlertInterrupt(int pin, void (*isr)()) {
  pinMode(pin, INPUT_PULLUP);   // board already has a 10 kΩ pull-up to 3.3 V; this is harmless
  attachInterrupt(digitalPinToInterrupt(pin), isr, FALLING);
}

// ============================================================================
// Learned-data backup (ESP32 NVS flash via Preferences)
// ============================================================================
bool Solar2S::saveLearnedData() {
#if SOLAR2S_HAS_NVS
  uint16_t rcomp0, tempco, fullcaprep, cycles, fullcapnom;
  if (!(readRegister(RCOMP0, rcomp0) && readRegister(TEMPCO, tempco) &&
        readRegister(FULLCAPREP, fullcaprep) && readRegister(CYCLES, cycles) &&
        readRegister(FULLCAPNOM, fullcapnom)))
    return false;
  Preferences p;
  if (!p.begin(NVS_NAMESPACE, false)) return false;
  p.putUChar("ver", NVS_VERSION);
  p.putUShort("design", mahToCapacity(_cfg.cellCapacity_mAh));
  p.putUShort("rcomp0", rcomp0);
  p.putUShort("tempco", tempco);
  p.putUShort("fcrep", fullcaprep);
  p.putUShort("cycles", cycles);
  p.putUShort("fcnom", fullcapnom);
  p.end();
  return true;
#else
  return false;
#endif
}

bool Solar2S::restoreLearnedData() {
#if SOLAR2S_HAS_NVS
  Preferences p;
  if (!p.begin(NVS_NAMESPACE, true)) return false;
  bool have = p.getUChar("ver", 0) == NVS_VERSION &&
              p.getUShort("design", 0) == mahToCapacity(_cfg.cellCapacity_mAh);
  uint16_t rcomp0 = p.getUShort("rcomp0", 0), tempco = p.getUShort("tempco", 0);
  uint16_t fcrep  = p.getUShort("fcrep", 0),  cycles = p.getUShort("cycles", 0);
  uint16_t fcnom  = p.getUShort("fcnom", 0);
  p.end();
  // Ignore missing data, data saved for a different battery capacity, or junk
  if (!have || fcnom == 0 || fcrep == 0) return false;

  // Restore sequence from UG6595 section 2.3.5 / 2.3.8
  writeAndVerify(RCOMP0, rcomp0);
  writeAndVerify(TEMPCO, tempco);
  writeRegister(FULLCAPREP, fcrep);
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    writeRegister(DQACC, fcnom / 2);
    writeRegister(DPACC, 0x0C80);
    delayMs(10);
    writeRegister(FULLCAPNOM, fcnom);
    if (readRegister(FULLCAPNOM) == fcnom && readRegister(DQACC) == fcnom / 2 &&
        readRegister(DPACC) == 0x0C80)
      break;
  }
  // Re-seed the mixing/available capacities from the voltage-based SOC
  uint16_t vfsoc = readRegister(VFSOC);
  if (vfsoc != 0xFFFF) {
    uint16_t cap = (uint16_t)(vfsoc / 25600.0f * fcnom);
    writeRegister(MIXCAP, cap);
    writeRegister(AVCAP, cap);
    delayMs(200);
  }
  writeAndVerify(CYCLES, cycles);
  return true;
#else
  return false;
#endif
}

void Solar2S::eraseLearnedData() {
#if SOLAR2S_HAS_NVS
  Preferences p;
  if (p.begin(NVS_NAMESPACE, false)) { p.clear(); p.end(); }
#endif
}
