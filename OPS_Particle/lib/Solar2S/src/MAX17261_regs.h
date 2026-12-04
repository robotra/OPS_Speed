// MAX17261_regs.h
// -----------------------------------------------------------------------------
// Register addresses and bit positions for the MAX17261 fuel gauge.
//
// Sources (Analog Devices):
//   * MAX17261 datasheet (register descriptions, alert thresholds, Config bits)
//   * UG6597  MAX1726x ModelGauge m5 EZ User Guide (Status bits, register types)
//   * UG6595  ModelGauge m5 Host Side Software Implementation Guide (init flow)
//
// You normally never need this file - the Solar2S class wraps everything -
// but it's here if you want to poke registers yourself with readRegister().
// -----------------------------------------------------------------------------
#pragma once
#include <stdint.h>

namespace max17261 {

// 7-bit I2C address (0x6C written as an 8-bit "write" address in ADI docs)
constexpr uint8_t I2C_ADDRESS = 0x36;

// ---- Register map (only the ones this library uses) ------------------------
enum Reg : uint8_t {
  STATUS      = 0x00,  // alert / power-on-reset flags (see StatusBit)
  VALRTTH     = 0x01,  // voltage alert: [15:8] max, [7:0] min, 20 mV/LSB, per cell
  TALRTTH     = 0x02,  // temperature alert: [15:8] max, [7:0] min, 1 °C/LSB, signed
  SALRTTH     = 0x03,  // state-of-charge alert: [15:8] max, [7:0] min, 1 %/LSB
  REPCAP      = 0x05,  // remaining capacity          (capacity type)
  REPSOC      = 0x06,  // reported state of charge    (1/256 % per LSB)
  AGE         = 0x07,  // FullCapRep / DesignCap      (1/256 % per LSB)
  TEMP        = 0x08,  // temperature                 (1/256 °C, signed)
  VCELL       = 0x09,  // cell voltage                (78.125 µV per LSB, per cell)
  CURRENT     = 0x0A,  // instantaneous current       (current type, signed)
  AVGCURRENT  = 0x0B,  // averaged current            (current type, signed)
  MIXCAP      = 0x0F,
  FULLCAPREP  = 0x10,  // learned full capacity       (capacity type)
  TTE         = 0x11,  // time to empty               (5.625 s per LSB)
  AVGTA       = 0x16,  // averaged temperature
  CYCLES      = 0x17,  // charge cycles               (1 % of a cycle per LSB)
  DESIGNCAP   = 0x18,  // battery capacity you tell it (capacity type)
  AVGVCELL    = 0x19,  // averaged cell voltage
  MAXMINTEMP  = 0x1A,
  MAXMINVOLT  = 0x1B,  // [15:8] max, [7:0] min, 20 mV per LSB, per cell
  MAXMINCURR  = 0x1C,
  CONFIG      = 0x1D,  // see ConfigBit
  ICHGTERM    = 0x1E,  // charge termination current  (current type)
  AVCAP       = 0x1F,
  TTF         = 0x20,  // time to full                (5.625 s per LSB)
  FULLCAPNOM  = 0x23,
  VEMPTY      = 0x3A,  // [15:7] empty V (10 mV/LSB), [6:0] recovery V (40 mV/LSB)
  RCOMP0      = 0x38,  // learned battery parameter
  TEMPCO      = 0x39,  // learned battery parameter
  FSTAT       = 0x3D,  // bit 0 = DNR (data not ready)
  DQACC       = 0x45,
  DPACC       = 0x46,
  COMMAND     = 0x60,
  IALRTTH     = 0xB4,  // current alert: [15:8] max, [7:0] min, 0.4 mV/Rsense per LSB, signed
  HIBCFG      = 0xBA,
  CONFIG2     = 0xBB,  // see Config2Bit
  MODELCFG    = 0xDB,  // bit 15 = Refresh (reload model)
  VFSOC       = 0xFF,
};

// ---- Status register (0x00) bits ------------------------------------------
enum StatusBit : uint16_t {
  ST_POR   = 1u << 1,   // power-on reset: gauge lost power and needs configuring
  ST_IMN   = 1u << 2,   // current below IAlrtTh min
  ST_BST   = 1u << 3,   // battery status (battery absent)
  ST_IMX   = 1u << 6,   // current above IAlrtTh max
  ST_DSOCI = 1u << 7,   // state of charge changed by 1 %
  ST_VMN   = 1u << 8,   // voltage below VAlrtTh min
  ST_TMN   = 1u << 9,   // temperature below TAlrtTh min
  ST_SMN   = 1u << 10,  // state of charge below SAlrtTh min
  ST_BI    = 1u << 11,  // battery insertion
  ST_VMX   = 1u << 12,  // voltage above VAlrtTh max
  ST_TMX   = 1u << 13,  // temperature above TAlrtTh max
  ST_SMX   = 1u << 14,  // state of charge above SAlrtTh max
  ST_BR    = 1u << 15,  // battery removal
};

// ---- Config register (0x1D) bits -------------------------------------------
enum ConfigBit : uint16_t {
  CFG_BER    = 1u << 0,
  CFG_BEI    = 1u << 1,
  CFG_AEN    = 1u << 2,   // enable the ALRT pin
  CFG_FTHRM  = 1u << 3,
  CFG_ETHRM  = 1u << 4,   // thermistor bias enable (this board has no thermistor)
  CFG_COMMSH = 1u << 6,
  CFG_SHDN   = 1u << 7,
  CFG_TEX    = 1u << 8,
  CFG_TEN    = 1u << 9,
  CFG_THSH   = 1u << 10,
  CFG_IS     = 1u << 11,  // current alerts sticky (must be cleared by software)
  CFG_VS     = 1u << 12,  // voltage alerts sticky
  CFG_TS     = 1u << 13,  // temperature alerts sticky
  CFG_SS     = 1u << 14,  // state-of-charge alerts sticky
  CFG_TSEL   = 1u << 15,  // 0 = internal die temperature, 1 = thermistor
};

// ---- Config2 register (0xBB) bits ------------------------------------------
enum Config2Bit : uint16_t {
  CFG2_DSOCEN = 1u << 7,  // ALRT on every 1 % change of state of charge
  CFG2_TALRTEN = 1u << 6, // temperature alerts enabled
  CFG2_LDMDL  = 1u << 5,
};

// ---- Fixed unit conversions -------------------------------------------------
constexpr float VCELL_V_PER_LSB   = 78.125e-6f;  // volts per LSB, per cell
constexpr float PERCENT_PER_LSB   = 1.0f / 256.0f;
constexpr float TEMP_C_PER_LSB    = 1.0f / 256.0f;
constexpr float TIME_S_PER_LSB    = 5.625f;
constexpr float CYCLES_PER_LSB    = 0.01f;       // 1 % of a full cycle
constexpr float CAP_VH_PER_LSB    = 5.0e-6f;     // divide by Rsense (ohms) -> Ah
constexpr float CUR_V_PER_LSB     = 1.5625e-6f;  // divide by Rsense (ohms) -> A
constexpr float IALRT_V_PER_LSB   = 0.4e-3f;     // divide by Rsense (ohms) -> A
constexpr float VALRT_V_PER_LSB   = 0.020f;      // per cell
constexpr uint16_t TIME_INVALID   = 0xFFFF;      // TTE/TTF "not applicable"

}  // namespace max17261
