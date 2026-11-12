// ============================================================
// POWER MONITOR MODULE
// power_monitor.h - INA219 telemetry + Samsung 35E SOC integration
//
// REVISION HISTORY
// v1.0.1
// - Initial INA219 integration for power telemetry.
// - Added rolling-average voltage/current/power monitoring.
// - Added operator-facing Serial telemetry with health state.
//
// v1.0.2
// - I2C pin assignment aligned with the latest hardware schematic.
// - Startup behavior documented for Arduino IDE offline maintenance.
// - Prepared module for future protection logic without wire-protocol changes.
//
// v1.0.3
// - Telemetry print period reduced to one line every 10 seconds.
// - Revision prepared after QA review of monitoring-only integration.
// - No protection logic added in this revision by design.
//
// v1.0.4
// - Monitoring-only stage documented explicitly for v4.2.3.
// - powerHasWarning() helper added for future safety integration.
// - Automatic shutdown is intentionally not enabled yet.

// v1.1.0 - Samsung 35E SOC Telemetry
// - Added a measured loaded-voltage SOC curve from the production Samsung 35E.
// - Added filtered, monotonic and slew-limited battery percentage estimation.
// - Added BATTERY_VALID and LOW_BATTERY source data for V2 status telemetry.
// - Preserved INA219 voltage/current telemetry and all Door protection logic.
// - No automatic low-voltage shutdown is enabled in this revision.
//
// Scope of this module:
// - INA219 initialization on dedicated I2C bus pins
// - Periodic telemetry sampling for voltage/current/power
// - Rolling average smoothing for operator-facing logs
// - Non-intrusive status classification for future protection logic
//
// Current stage:
// - Telemetry only
// - No transport changes
// - No forced safety stop yet
// ============================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>

// Periodic "[PWR] Telemetry" line every POWER_PRINT_MS.
// Boot lines (sensor READY / first sample) remain controlled by LOG_POWER.
#ifndef POWER_PERIODIC_TELEMETRY_ENABLED
#define POWER_PERIODIC_TELEMETRY_ENABLED 0
#endif

#ifndef PIN_I2C_SDA
#error "PIN_I2C_SDA must be defined before including power_monitor.h"
#endif

#ifndef PIN_I2C_SCL
#error "PIN_I2C_SCL must be defined before including power_monitor.h"
#endif

namespace _power {
  static const uint32_t POWER_SAMPLE_MS = 50;
  static const uint32_t POWER_PRINT_MS = 10000;
  static const uint8_t AVG_WINDOW = 8;

  // INA219 measures the 1S Li-ion battery line before the boost converters.
  // WARN_BUS_VOLTAGE_V affects Health text only; it drives no protection.
  // In the measured Samsung 35E curve, 3.40 V under WARM load is about 27%.
  static const float WARN_BUS_VOLTAGE_V = 3.40f;
  static const float WARN_CURRENT_MA = 900.0f;
  static const float WARN_POWER_MW = 3500.0f;

  static const uint8_t BATTERY_LOW_PERCENT = 20U;
  static const uint32_t BATTERY_SOC_UPDATE_MS = 1000UL;
  static const uint32_t BATTERY_SOC_DROP_STEP_MS = 15000UL;

  struct BatterySocPoint {
    uint16_t millivolts;
    uint8_t percent;
  };

  // Empirical loaded-voltage curve measured in this exact module with:
  // Samsung INR18650-35E + Lamp WARM + Door idle.
  // Points are ordered from the lowest voltage to the highest voltage.
  static const BatterySocPoint BATTERY_SOC_CURVE[] = {
    {2460U,   0U},
    {2600U,   1U},
    {2700U,   2U},
    {2800U,   4U},
    {2900U,   6U},
    {3000U,   8U},
    {3100U,  11U},
    {3200U,  14U},
    {3300U,  18U},
    {3400U,  27U},
    {3500U,  37U},
    {3600U,  49U},
    {3700U,  61U},
    {3800U,  71U},
    {3900U,  80U},
    {3940U,  84U},
    {4000U,  95U},
    {4072U, 100U}
  };

  static const uint8_t BATTERY_SOC_CURVE_COUNT =
      (uint8_t)(sizeof(BATTERY_SOC_CURVE) / sizeof(BATTERY_SOC_CURVE[0]));

  struct PowerStatus {
    bool sensorReady = false;
    bool sampleValid = false;
    bool warnVoltage = false;
    bool warnCurrent = false;
    bool warnPower = false;
    float shuntVoltage_mV = 0.0f;
    float busVoltage_V = 0.0f;
    float loadVoltage_V = 0.0f;
    float current_mA = 0.0f;
    float power_mW = 0.0f;
    float avgBusVoltage_V = 0.0f;
    float avgCurrent_mA = 0.0f;
    float avgPower_mW = 0.0f;
    float batteryFilteredVoltage_V = 0.0f;
    uint8_t batteryPercent = ROBCO_BATTERY_PERCENT_UNKNOWN;
    bool batteryPercentValid = false;
    bool lowBattery = false;
    uint32_t batterySocLastUpdateMs = 0;
    uint32_t batterySocLastDropMs = 0;
    uint32_t lastSampleMs = 0;
    uint32_t lastPrintMs = 0;
  };

  TwoWire powerWire = TwoWire(0);
  Adafruit_INA219 ina219;
  PowerStatus status;
  float histBusV[AVG_WINDOW] = {0};
  float histCurrent[AVG_WINDOW] = {0};
  float histPower[AVG_WINDOW] = {0};
  uint8_t histIndex = 0;
  uint8_t histCount = 0;
}

inline const char* powerHealthName() {
  if (!_power::status.sensorReady) return "NO_SENSOR";
  if (_power::status.warnVoltage || _power::status.warnCurrent || _power::status.warnPower) return "WARN";
  return "OK";
}

inline const _power::PowerStatus& powerGetStatus() {
  return _power::status;
}

inline bool powerHasWarning() {
  return _power::status.warnVoltage ||
         _power::status.warnCurrent ||
         _power::status.warnPower;
}

inline bool powerBatteryPercentIsValid() {
  return _power::status.batteryPercentValid &&
         _power::status.batteryPercent <= 100U;
}

inline uint8_t powerGetBatteryPercent() {
  return powerBatteryPercentIsValid()
      ? _power::status.batteryPercent
      : ROBCO_BATTERY_PERCENT_UNKNOWN;
}

inline bool powerBatteryIsLow() {
  return _power::status.lowBattery;
}

inline uint8_t powerSocFromMillivolts(uint16_t millivolts) {
  using namespace _power;

  if (millivolts <= BATTERY_SOC_CURVE[0].millivolts) {
    return BATTERY_SOC_CURVE[0].percent;
  }

  const uint8_t last = BATTERY_SOC_CURVE_COUNT - 1U;
  if (millivolts >= BATTERY_SOC_CURVE[last].millivolts) {
    return BATTERY_SOC_CURVE[last].percent;
  }

  for (uint8_t i = 1U; i < BATTERY_SOC_CURVE_COUNT; ++i) {
    const BatterySocPoint& high = BATTERY_SOC_CURVE[i];
    if (millivolts > high.millivolts) continue;

    const BatterySocPoint& low = BATTERY_SOC_CURVE[i - 1U];
    const uint16_t voltageSpan = high.millivolts - low.millivolts;
    const uint8_t percentSpan = high.percent - low.percent;
    const uint16_t voltageOffset = millivolts - low.millivolts;

    if (voltageSpan == 0U) return low.percent;

    const uint16_t interpolated =
        (uint16_t)low.percent +
        ((uint32_t)percentSpan * voltageOffset + (voltageSpan / 2U)) /
            voltageSpan;

    return (uint8_t)constrain((int)interpolated, 0, 100);
  }

  return 0U;
}

inline void powerUpdateBatterySoc() {
  using namespace _power;
  if (!status.sensorReady || !status.sampleValid) return;
  if (!isfinite(status.avgBusVoltage_V) || status.avgBusVoltage_V <= 0.0f) return;

  const uint32_t now = millis();
  if ((uint32_t)(now - status.batterySocLastUpdateMs) <
      BATTERY_SOC_UPDATE_MS) {
    return;
  }
  status.batterySocLastUpdateMs = now;

  // A slow EMA sits on top of the existing 8-sample rolling average.
  if (status.batteryFilteredVoltage_V <= 0.0f) {
    status.batteryFilteredVoltage_V = status.avgBusVoltage_V;
  } else {
    status.batteryFilteredVoltage_V =
        status.batteryFilteredVoltage_V * 0.90f +
        status.avgBusVoltage_V * 0.10f;
  }

  float millivoltsFloat = status.batteryFilteredVoltage_V * 1000.0f;
  millivoltsFloat = constrain(millivoltsFloat, 0.0f, 65535.0f);
  const uint16_t filteredMillivolts =
      (uint16_t)(millivoltsFloat + 0.5f);
  const uint8_t rawPercent = powerSocFromMillivolts(filteredMillivolts);

  if (!status.batteryPercentValid) {
    status.batteryPercent = rawPercent;
    status.batteryPercentValid = true;
    status.batterySocLastDropMs = now;
  } else if (rawPercent < status.batteryPercent) {
    // Motor movement can momentarily pull voltage down. Permit only one
    // percentage-point decrease per interval; never jump several points.
    if ((uint32_t)(now - status.batterySocLastDropMs) >=
        BATTERY_SOC_DROP_STEP_MS) {
      status.batteryPercent--;
      status.batterySocLastDropMs = now;
    }
  }
  // No upward correction during one boot. The production module is charged
  // while switched off, so each boot starts a new valid SOC estimate.

  status.lowBattery = status.batteryPercentValid &&
                      status.batteryPercent <= BATTERY_LOW_PERCENT;
}

inline void powerPushAverages(float busV, float currentmA, float powermW) {
  using namespace _power;
  histBusV[histIndex] = busV;
  histCurrent[histIndex] = currentmA;
  histPower[histIndex] = powermW;
  histIndex = (uint8_t)((histIndex + 1) % AVG_WINDOW);
  if (histCount < AVG_WINDOW) histCount++;

  float sumBus = 0.0f;
  float sumCur = 0.0f;
  float sumPwr = 0.0f;
  for (uint8_t i = 0; i < histCount; ++i) {
    sumBus += histBusV[i];
    sumCur += histCurrent[i];
    sumPwr += histPower[i];
  }
  status.avgBusVoltage_V = (histCount > 0) ? (sumBus / histCount) : 0.0f;
  status.avgCurrent_mA = (histCount > 0) ? (sumCur / histCount) : 0.0f;
  status.avgPower_mW = (histCount > 0) ? (sumPwr / histCount) : 0.0f;
}

inline void powerSampleNow() {
  using namespace _power;
  if (!status.sensorReady) return;

  status.shuntVoltage_mV = ina219.getShuntVoltage_mV();
  status.busVoltage_V = ina219.getBusVoltage_V();
  status.current_mA = ina219.getCurrent_mA();
  status.power_mW = ina219.getPower_mW();
  status.loadVoltage_V = status.busVoltage_V + (status.shuntVoltage_mV / 1000.0f);
  status.sampleValid = isfinite(status.busVoltage_V) && isfinite(status.current_mA) && isfinite(status.power_mW);
  status.lastSampleMs = millis();

  if (!status.sampleValid) return;

  powerPushAverages(status.busVoltage_V, status.current_mA, status.power_mW);
  status.warnVoltage = (status.avgBusVoltage_V > 0.0f && status.avgBusVoltage_V < WARN_BUS_VOLTAGE_V);
  status.warnCurrent = (fabs(status.avgCurrent_mA) > WARN_CURRENT_MA);
  status.warnPower = (status.avgPower_mW > WARN_POWER_MW);
  powerUpdateBatterySoc();
}

inline void powerPrintTelemetry() {
  using namespace _power;
  if (!status.sensorReady) {
    Serial.println("[PWR] INA219            | Status: NOT FOUND");
    return;
  }
  if (!status.sampleValid) {
    Serial.println("[PWR] INA219            | Status: INVALID SAMPLE");
    return;
  }

  Serial.printf(
    "[PWR] Telemetry         | Vbus: %.3f V | Vload: %.3f V | I: %.1f mA | "
    "P: %.1f mW | AvgV: %.3f V | AvgI: %.1f mA | Bat:%s%u | Health:%s\n",
    status.busVoltage_V,
    status.loadVoltage_V,
    status.current_mA,
    status.power_mW,
    status.avgBusVoltage_V,
    status.avgCurrent_mA,
    status.batteryPercentValid ? "" : "?",
    (unsigned)(status.batteryPercentValid ? status.batteryPercent : 0U),
    powerHealthName()
  );
}

inline void powerSetup() {
#if POWER_MONITOR_ENABLED
  using namespace _power;
  powerWire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  powerWire.setClock(100000);
  powerWire.setTimeOut(20);  // milliseconds, per bus operation

  status.sensorReady = ina219.begin(&powerWire);
  status.sampleValid = false;
  status.warnVoltage = false;
  status.warnCurrent = false;
  status.warnPower = false;
  status.batteryFilteredVoltage_V = 0.0f;
  status.batteryPercent = ROBCO_BATTERY_PERCENT_UNKNOWN;
  status.batteryPercentValid = false;
  status.lowBattery = false;
  status.batterySocLastUpdateMs = 0U;
  status.batterySocLastDropMs = 0U;
  status.lastSampleMs = 0;
  status.lastPrintMs = 0;

  if (status.sensorReady) {
    ina219.setCalibration_32V_2A();
#if LOG_POWER
  Serial.printf("[PWR] INA219            | Status: READY | SDA: GP%d | SCL: GP%d\n", PIN_I2C_SDA, PIN_I2C_SCL);
#endif
    powerSampleNow();
#if LOG_POWER
    powerPrintTelemetry();
#endif
  } else {
#if LOG_POWER
Serial.printf("[PWR] INA219            | Status: NOT FOUND | SDA: GP%d | SCL: GP%d\n", PIN_I2C_SDA, PIN_I2C_SCL);
#endif
  }
#else
  _power::status.sensorReady = false;
  _power::status.sampleValid = false;
#if LOG_POWER
  Serial.println("[PWR] INA219            | Disabled by config");
#endif
#endif
}

inline void powerLoop() {
#if POWER_MONITOR_ENABLED
  using namespace _power;
  uint32_t now = millis();

  if (status.sensorReady && (now - status.lastSampleMs) >= POWER_SAMPLE_MS) {
    powerSampleNow();
  }

#if LOG_POWER && POWER_PERIODIC_TELEMETRY_ENABLED
  if ((now - status.lastPrintMs) >= POWER_PRINT_MS) {
    status.lastPrintMs = now;
    powerPrintTelemetry();
  }
#endif
#endif
}
