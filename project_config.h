// ============================================================
// project_config.h - shared types & timing constants
// Include this FIRST in Wall_Lamps_Stage4_final.ino and in every
// module header that needs SmartButton / timing values.
//
// REVISION HISTORY:
// v1.0.0
// - Shared project constants file introduced.
// - SmartButton helper class centralized for all modules.
// - Common debounce and long-press timing moved out of local files.
//
// v1.7.0
// - Audio integration refactor introduced shared action constants.
// - Lamp transport actions standardized for ON and OFF events.
// - Cross-file protocol drift risk reduced by centralizing IDs.
//
// v1.7.1
// - Compile-time integration issue fixed.
// - Shared action constants moved to the config header as the single source of truth.
// - Include order clarified for Arduino IDE builds.
//
// v1.8.0
// - Door/audio protocol expanded to the dedicated 5-event door model.
// - OPEN, CLOSE, OPENED, CLOSED and STOPPED constants added.
// - Shared contract updated for both firmware and receiver side validation.
//
// v1.8.1
// - Revision history restored for transparent offline maintenance.
// - Comment blocks normalized in English for release documentation.
// - Final shared header aligned with the audited firmware package.
//
// v1.8.2
// - Documented the planned 5-event DOOR_ACT_* protocol as the active contract.
// - Old ACT_TRIGGER / ACT_OPEN / ACT_CLOSE door model is intentionally retired.
// ============================================================
#pragma once
#include <Arduino.h>

// ============================================================
// Runtime build configuration - v4.2.4 Log-Cleanup-FastDoor
// ============================================================
#ifndef LOG_NET_BOOT
#define LOG_NET_BOOT 1
#endif
#ifndef LOG_NET_TELEMETRY
#define LOG_NET_TELEMETRY 0
#endif
#ifndef LOG_NET_ERRORS
#define LOG_NET_ERRORS 1
#endif
#ifndef LOG_LAMP_EVENTS
#define LOG_LAMP_EVENTS 1
#endif
#ifndef LOG_LAMP_HEARTBEAT
#define LOG_LAMP_HEARTBEAT 0
#endif
#ifndef LOG_DOOR_EVENTS
#define LOG_DOOR_EVENTS 1
#endif
#ifndef LOG_DOOR_HEARTBEAT
#define LOG_DOOR_HEARTBEAT 0
#endif
#ifndef POWER_MONITOR_ENABLED
#define POWER_MONITOR_ENABLED 1
#endif
#ifndef LOG_POWER
#define LOG_POWER 1
#endif

static const uint32_t DEBOUNCE_MS = 40;
static const uint32_t LONG_PRESS_MS = 500;

// Lamp/audio transport actions
static const uint8_t ACT_ON = 1;
static const uint8_t ACT_OFF = 2;

// Door audio contract: 5 semantic events
// The old trigger-style door contract is intentionally retired.
// Audio Engine RX must use this DOOR_ACT_* model for v4.2.3 and later.
static const uint8_t DOOR_ACT_OPEN    = 3;
static const uint8_t DOOR_ACT_CLOSE   = 4;
static const uint8_t DOOR_ACT_OPENED  = 5;
static const uint8_t DOOR_ACT_CLOSED  = 6;
static const uint8_t DOOR_ACT_STOPPED = 7;

class SmartButton {
public:
  explicit SmartButton(uint8_t p) : pin(p) {}

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    lastRaw = stableState = digitalRead(pin);
  }

  void update() {
    shortPress = false;
    longPress = false;
    uint32_t now = millis();
    bool raw = digitalRead(pin);

    if (raw != lastRaw) {
      lastDebounce = now;
      lastRaw = raw;
    }
    if ((now - lastDebounce) < DEBOUNCE_MS) return;

    if (raw != stableState) {
      stableState = raw;
      if (stableState == LOW) {
        pressStart = now;
        longFired = false;
      } else if (!longFired) {
        shortPress = true;
      }
    }

    if (stableState == LOW && !longFired && (now - pressStart) >= LONG_PRESS_MS) {
      longFired = true;
      longPress = true;
    }
  }

  bool wasShortPressed() const { return shortPress; }
  bool wasLongPressed() const { return longPress; }

private:
  uint8_t pin;
  bool lastRaw = HIGH;
  bool stableState = HIGH;
  bool shortPress = false;
  bool longPress = false;
  bool longFired = false;
  uint32_t lastDebounce = 0;
  uint32_t pressStart = 0;
};
