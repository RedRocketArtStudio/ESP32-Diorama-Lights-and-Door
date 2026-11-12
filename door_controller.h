// ============================================================
// DOOR CONTROLLER MODULE
// door_controller.h - final audited variant
//
// Wiring:
// Limit switch electrical contract: NC-to-GND when not pressed;
// pressed limit opens the circuit and reads HIGH via INPUT_PULLUP.
// GP10 -> Door button (pin 2 -> GND)
// GP8  -> Limit SW #1 (PIN_DOOR_SW1): HIGH = door CLOSED
// GP9  -> Limit SW #2 (PIN_DOOR_SW2): HIGH = door OPEN
// GP7  -> DRV8833 IN1: physical CLOSE direction
// GP6  -> DRV8833 IN2: physical OPEN direction
// See "Physical wiring verified for Stage 5" below the pin defines.
//
// State machine:
// CLOSED -> [button] -> MOVING_OPEN
// OPEN -> [button] -> MOVING_CLOSE
// MOVING_OPEN -> [button] -> STOPPING -> STOPPED_MID
// MOVING_CLOSE -> [button] -> STOPPING -> STOPPED_MID
// MOVING_OPEN -> [SW2] -> OPEN
// MOVING_CLOSE -> [SW1] -> CLOSED
// STOPPED_MID -> [button] -> reverse of last direction
// ERROR -> [button] -> validated recovery only, no blind motor start
//
// REVISION HISTORY:
// v1.0.0
// - Initial door motor controller module created.
// - Button, two limit switches and DRV8833 outputs mapped.
// - Basic open and close movement states added.
//
// v1.4.0
// - Unified serial monitoring format introduced.
// - Door state and direction logging normalized.
// - Runtime diagnostic output improved for manual bench testing.
//
// v1.6.0
// - Door event callback path connected to the external audio transport layer.
// - Open and close movement actions began generating external events.
// - Door logging aligned with the monitored firmware package.
//
// v1.8.1
// - Stable monitored state machine finalized.
// - Manual stop, stopped-mid recovery and timeout error handling preserved.
// - Limit switch debounce integrated into the runtime loop.
//
// v1.9.0
// - Door event model upgraded to five dedicated actions.
// - OPEN, CLOSE, OPENED, CLOSED and STOPPED wired into state transitions.
// - Duplicate semantic overload from the previous trigger-style model removed.
//
// v1.9.1
// - STOPPED event duplicate guard retained through stopEventSent.
// - Transition guards added to startOpen, startClose and enterStopping.
// - Full revision history restored for Arduino IDE based maintenance.
//
// v1.9.2
// - STOPPING timeout edge case fixed by rebasing moveStartMs at manual stop.
// - Release notes expanded to keep field revisions readable without Git.
//
// v1.9.3
// - Documented NC-to-GND limit switch contract: unpressed switch pulls to GND, pressed limit reads HIGH.
// - Restored dual-limit conflict guard in setup and runtime loop.
// - Reworked ERROR recovery so button press validates switches before any movement.
// - Added DRV8833 PWM soft-start and duty-cycle limit for reduced mechanical shock.

// Stage 5 Direction/Limit Mapping Fix
// - Corrected physical CLOSED limit mapping to GP8.
// - Corrected physical OPEN limit mapping to GP9.
// - Corrected motorApplyOpen() to use the physical opening direction.
// - Corrected motorApplyClose() to use the physical closing direction.
// - Preserved Door state machine, PWM, soft-start, timeout and V1/V2 contracts.
//
// v1.9.4 - Start Limit Guards
// - Added destination-limit validation before every OPEN and CLOSE start.
// - Prevented PWM activation when the requested destination limit is already active.
// - Added dual-limit conflict rejection before motor startup.
// - Preserved movement away from the opposite active limit.
// - Preserved manual STOP, STOPPED_MID reversal, timeout, events and PWM profile.
//
// v1.9.5 - Error Reason Logging
// - Runtime dual-limit conflict now logs "ERROR Dual Limit".
// - Movement timeout now logs "ERROR Timeout" explicitly.
// - Header GPIO comments aligned with the verified Stage 5 wiring.
// ============================================================

#pragma once
#include <Arduino.h>
#include "project_config.h"

#define PIN_DOOR_BTN 10
#define PIN_DOOR_SW1 8
#define PIN_DOOR_SW2 9
#define PIN_DOOR_IN1 7
#define PIN_DOOR_IN2 6

// Physical wiring verified for Stage 5:
// GP10 -> Door button
// GP8  -> CLOSED limit: HIGH when physical closed limit is active
// GP9  -> OPEN limit: HIGH when physical open limit is active
// GP7  -> DRV8833 direction that physically closes the door
// GP6  -> DRV8833 direction that physically opens the door
//
// Logical mapping:
// PIN_DOOR_SW1 -> CLOSED limit
// PIN_DOOR_SW2 -> OPEN limit
// motorApplyOpen() -> physical opening direction
// motorApplyClose() -> physical closing direction

static const uint32_t DOOR_TIMEOUT_MS = 15000;
static const uint32_t DOOR_REVERSE_PAUSE_MS = 50;
static const uint32_t DOOR_SW_DEBOUNCE_MS = 20;

static const bool DOOR_LIMIT_ACTIVE = HIGH;
static const uint32_t DOOR_PWM_FREQ = 20000;
static const uint8_t DOOR_PWM_RES_BITS = 8;
static const uint8_t DOOR_DUTY_START = 80;
static const uint8_t DOOR_DUTY_CRUISE = 230;
static const uint32_t DOOR_SOFTSTART_MS = 400;
static const uint8_t DOOR_DUTY_MAX = DOOR_DUTY_CRUISE;  // Compatibility alias.

enum DoorState : uint8_t {
  DOOR_CLOSED,
  DOOR_OPEN,
  DOOR_MOVING_OPEN,
  DOOR_MOVING_CLOSE,
  DOOR_STOPPING,
  DOOR_STOPPED_MID,
  DOOR_UNKNOWN,
  DOOR_ERROR
};

enum DoorDirection : uint8_t {
  DDIR_NONE,
  DDIR_OPEN,
  DDIR_CLOSE
};

inline const char* doorStateName(DoorState s) {
  static const char* const n[] = {
    "CLOSED", "OPEN", "MOVING_OPEN", "MOVING_CLOSE",
    "STOPPING", "STOPPED_MID", "UNKNOWN", "ERROR"
  };
  static_assert((sizeof(n) / sizeof(n[0])) == (DOOR_ERROR + 1u), "doorStateName sync");
  return (s <= DOOR_ERROR) ? n[s] : "?";
}

inline const char* doorDirName(DoorDirection d) {
  static const char* const n[] = {"NONE", "OPEN", "CLOSE"};
  return (d <= DDIR_CLOSE) ? n[d] : "?";
}

namespace _door {
  typedef void (*DoorEventCallback)(uint8_t action);

  SmartButton btn(PIN_DOOR_BTN);
  DoorState state = DOOR_UNKNOWN;
  DoorDirection lastDir = DDIR_NONE;
  uint32_t moveStartMs = 0;
  uint32_t stopTimeMs = 0;
  bool stopEventSent = false;
  uint8_t motorDuty = 0;
  uint8_t motorTargetDuty = 0;
  uint32_t lastRampMs = 0;
  DoorEventCallback onDoorEvent = nullptr;

  struct SwDebounce {
    bool lastRaw = HIGH;
    bool stable = HIGH;
    uint32_t changedMs = 0;
  };

  SwDebounce sw1, sw2;

inline void motorApplyOpen(uint8_t duty) {
  ledcWrite(PIN_DOOR_IN1, 0);
  ledcWrite(PIN_DOOR_IN2, duty);
}

inline void motorApplyClose(uint8_t duty) {
  ledcWrite(PIN_DOOR_IN1, duty);
  ledcWrite(PIN_DOOR_IN2, 0);
}

  inline void motorOpen() {
    motorDuty = DOOR_DUTY_START;
    motorTargetDuty = DOOR_DUTY_CRUISE;
    lastRampMs = millis();
    motorApplyOpen(motorDuty);
  }

  inline void motorClose() {
    motorDuty = DOOR_DUTY_START;
    motorTargetDuty = DOOR_DUTY_CRUISE;
    lastRampMs = millis();
    motorApplyClose(motorDuty);
  }

  inline void motorStop() {
    motorDuty = 0;
    motorTargetDuty = 0;
    ledcWrite(PIN_DOOR_IN1, 0);
    ledcWrite(PIN_DOOR_IN2, 0);
  }

  void updateMotorRamp() {
    if (!(state == DOOR_MOVING_OPEN || state == DOOR_MOVING_CLOSE)) return;

    uint32_t now = millis();
    uint32_t elapsed = now - moveStartMs;
    uint8_t nextDuty = DOOR_DUTY_CRUISE;

    if (elapsed < DOOR_SOFTSTART_MS) {
      const uint16_t dutyDelta = (uint16_t)DOOR_DUTY_CRUISE - DOOR_DUTY_START;
      nextDuty = (uint8_t)(DOOR_DUTY_START + ((uint32_t)dutyDelta * elapsed) / DOOR_SOFTSTART_MS);
      if (nextDuty > DOOR_DUTY_CRUISE) nextDuty = DOOR_DUTY_CRUISE;
    }

    if (nextDuty == motorDuty) return;
    motorDuty = nextDuty;

    if (state == DOOR_MOVING_OPEN) motorApplyOpen(motorDuty);
    else if (state == DOOR_MOVING_CLOSE) motorApplyClose(motorDuty);
  }

  bool readSwitch(SwDebounce& sw, uint8_t pin) {
    uint32_t now = millis();
    bool raw = digitalRead(pin);
    if (raw != sw.lastRaw) {
      sw.lastRaw = raw;
      sw.changedMs = now;
    }
    if ((now - sw.changedMs) >= DOOR_SW_DEBOUNCE_MS) sw.stable = raw;
    return sw.stable;
  }

  void logDoorEvent(const char* event, uint32_t travelMs = 0) {
#if LOG_DOOR_EVENTS
    Serial.printf("[DOOR] %-16s | State: %-12s | Dir: %-5s", event, doorStateName(state), doorDirName(lastDir));
    if (travelMs > 0) Serial.printf(" | Time: %lu ms", (unsigned long)travelMs);
    Serial.println();
#endif
  }

void startOpen() {
  if (!(state == DOOR_CLOSED ||
        state == DOOR_STOPPED_MID ||
        state == DOOR_UNKNOWN)) {
    return;
  }

  // Validate both destination inputs before applying any PWM.
  // SW1 = CLOSED limit; SW2 = OPEN limit.
  const bool closedActive = readSwitch(sw1, PIN_DOOR_SW1);
  const bool openActive = readSwitch(sw2, PIN_DOOR_SW2);

  if (closedActive && openActive) {
    motorStop();
    state = DOOR_ERROR;
    lastDir = DDIR_NONE;
    logDoorEvent("Start Blocked Dual Limit");
    return;
  }

  if (openActive) {
    motorStop();
    state = DOOR_OPEN;
    lastDir = DDIR_NONE;
    logDoorEvent("Already Open");
    return;
  }

  // An active CLOSED limit does not block OPEN because movement is away from it.
  motorOpen();
  state = DOOR_MOVING_OPEN;
  lastDir = DDIR_OPEN;
  moveStartMs = millis();
  stopEventSent = false;
  if (onDoorEvent) onDoorEvent(DOOR_ACT_OPEN);
  logDoorEvent("Motor Start");
}

void startClose() {
  if (!(state == DOOR_OPEN ||
        state == DOOR_STOPPED_MID ||
        state == DOOR_UNKNOWN)) {
    return;
  }

  // Validate both destination inputs before applying any PWM.
  // SW1 = CLOSED limit; SW2 = OPEN limit.
  const bool closedActive = readSwitch(sw1, PIN_DOOR_SW1);
  const bool openActive = readSwitch(sw2, PIN_DOOR_SW2);

  if (closedActive && openActive) {
    motorStop();
    state = DOOR_ERROR;
    lastDir = DDIR_NONE;
    logDoorEvent("Start Blocked Dual Limit");
    return;
  }

  if (closedActive) {
    motorStop();
    state = DOOR_CLOSED;
    lastDir = DDIR_NONE;
    logDoorEvent("Already Closed");
    return;
  }

  // An active OPEN limit does not block CLOSE because movement is away from it.
  motorClose();
  state = DOOR_MOVING_CLOSE;
  lastDir = DDIR_CLOSE;
  moveStartMs = millis();
  stopEventSent = false;
  if (onDoorEvent) onDoorEvent(DOOR_ACT_CLOSE);
  logDoorEvent("Motor Start");
}


  void enterStopping() {
    if (!(state == DOOR_MOVING_OPEN || state == DOOR_MOVING_CLOSE)) return;
    motorStop();
    uint32_t now = millis();
    uint32_t travelMs = now - moveStartMs;
    state = DOOR_STOPPING;
    stopTimeMs = now;
    moveStartMs = now;
    if (!stopEventSent && onDoorEvent) {
      onDoorEvent(DOOR_ACT_STOPPED);
      stopEventSent = true;
    }
    logDoorEvent("Manual Stop", travelMs);
  }

  void enterError(const char* reason = "ERROR Timeout") {
    motorStop();
    state = DOOR_ERROR;
    if (!stopEventSent && onDoorEvent) {
      onDoorEvent(DOOR_ACT_STOPPED);
      stopEventSent = true;
    }
    logDoorEvent(reason);
  }

  void recoverFromError() {
    motorStop();

    bool sw1val = readSwitch(sw1, PIN_DOOR_SW1);
    bool sw2val = readSwitch(sw2, PIN_DOOR_SW2);

    if (sw1val == DOOR_LIMIT_ACTIVE && sw2val == DOOR_LIMIT_ACTIVE) {
      state = DOOR_ERROR;
      logDoorEvent("Recovery Blocked");
      return;
    }

    if (sw1val == DOOR_LIMIT_ACTIVE) {
      state = DOOR_CLOSED;
      lastDir = DDIR_NONE;
      logDoorEvent("Recovered Closed");
      return;
    }

    if (sw2val == DOOR_LIMIT_ACTIVE) {
      state = DOOR_OPEN;
      lastDir = DDIR_NONE;
      logDoorEvent("Recovered Open");
      return;
    }

    state = DOOR_UNKNOWN;
    lastDir = DDIR_NONE;
    logDoorEvent("Recovered Unknown");
  }

  void handleButton() {
    switch (state) {
      case DOOR_CLOSED:
        Serial.println("[BTN] Door Button | Action: pressed | Was: CLOSED");
        startOpen();
        break;
      case DOOR_OPEN:
        Serial.println("[BTN] Door Button | Action: pressed | Was: OPEN");
        startClose();
        break;
      case DOOR_MOVING_OPEN:
        Serial.println("[BTN] Door Button | Action: pressed | Was: MOVING_OPEN");
        enterStopping();
        break;
      case DOOR_MOVING_CLOSE:
        Serial.println("[BTN] Door Button | Action: pressed | Was: MOVING_CLOSE");
        enterStopping();
        break;
      case DOOR_STOPPING:
        Serial.println("[BTN] Door Button | Action: ignored | Reason: STOPPING pause");
        break;
      case DOOR_STOPPED_MID:
        Serial.println("[BTN] Door Button | Action: pressed | Was: STOPPED_MID");
        if (lastDir == DDIR_OPEN) startClose();
        else if (lastDir == DDIR_CLOSE) startOpen();
        else startClose();
        break;
      case DOOR_UNKNOWN:
        Serial.println("[BTN] Door Button | Action: pressed | Was: UNKNOWN");
        startClose();
        break;
      case DOOR_ERROR:
        Serial.println("[BTN] Door Button | Action: recovery | Was: ERROR");
        recoverFromError();
        break;
      default:
        motorStop();
        state = DOOR_ERROR;
        logDoorEvent("Guard Default");
        break;
    }
  }
}

inline void doorSetup() {
  ledcAttach(PIN_DOOR_IN1, DOOR_PWM_FREQ, DOOR_PWM_RES_BITS);
  ledcAttach(PIN_DOOR_IN2, DOOR_PWM_FREQ, DOOR_PWM_RES_BITS);
  pinMode(PIN_DOOR_SW1, INPUT_PULLUP);
  pinMode(PIN_DOOR_SW2, INPUT_PULLUP);

  _door::motorStop();
  _door::btn.begin();

  bool sw1 = digitalRead(PIN_DOOR_SW1);
  bool sw2 = digitalRead(PIN_DOOR_SW2);
  _door::sw1.stable = _door::sw1.lastRaw = sw1;
  _door::sw2.stable = _door::sw2.lastRaw = sw2;

  if (sw1 == DOOR_LIMIT_ACTIVE && sw2 == DOOR_LIMIT_ACTIVE) {
    _door::motorStop();
    _door::state = DOOR_ERROR;
  } else if (sw1 == DOOR_LIMIT_ACTIVE) {
    _door::state = DOOR_CLOSED;
  } else if (sw2 == DOOR_LIMIT_ACTIVE) {
    _door::state = DOOR_OPEN;
  } else {
    _door::state = DOOR_UNKNOWN;
  }

  Serial.printf("[INFO] Door init | State: %-12s | Dir: %-5s\n", doorStateName(_door::state), doorDirName(_door::lastDir));
  Serial.printf("[INFO] Door pins | BTN=GP%d SW1=GP%d SW2=GP%d IN1=GP%d IN2=GP%d\n", PIN_DOOR_BTN, PIN_DOOR_SW1, PIN_DOOR_SW2, PIN_DOOR_IN1, PIN_DOOR_IN2);
  Serial.printf("[INFO] Door PWM  | Freq=%lu Hz DutyStart=%u DutyMax=%u\n", (unsigned long)DOOR_PWM_FREQ, (unsigned)DOOR_DUTY_START, (unsigned)DOOR_DUTY_MAX);
}

inline void doorLoop() {
  using namespace _door;

  btn.update();
  uint32_t now = millis();
  bool sw1val = readSwitch(sw1, PIN_DOOR_SW1);
  bool sw2val = readSwitch(sw2, PIN_DOOR_SW2);

  if (sw1val == DOOR_LIMIT_ACTIVE && sw2val == DOOR_LIMIT_ACTIVE) {
    if (state != DOOR_ERROR) enterError("ERROR Dual Limit");
    return;
  }

  updateMotorRamp();

  bool limitFired = false;
  if (state == DOOR_MOVING_OPEN && sw2val == DOOR_LIMIT_ACTIVE) {
    uint32_t elapsedO = now - moveStartMs;
    motorStop();
    state = DOOR_OPEN;
    stopEventSent = false;
    limitFired = true;
    if (onDoorEvent) onDoorEvent(DOOR_ACT_OPENED);
    logDoorEvent("Limit OPEN", elapsedO);
  } else if (state == DOOR_MOVING_CLOSE && sw1val == DOOR_LIMIT_ACTIVE) {
    uint32_t elapsedC = now - moveStartMs;
    motorStop();
    state = DOOR_CLOSED;
    stopEventSent = false;
    limitFired = true;
    if (onDoorEvent) onDoorEvent(DOOR_ACT_CLOSED);
    logDoorEvent("Limit CLOSED", elapsedC);
  }

  if (!limitFired &&
      (state == DOOR_MOVING_OPEN || state == DOOR_MOVING_CLOSE || state == DOOR_STOPPING) &&
      (now - moveStartMs) >= DOOR_TIMEOUT_MS) {
    enterError("ERROR Timeout");
  }

  if (state == DOOR_STOPPING && (now - stopTimeMs) >= DOOR_REVERSE_PAUSE_MS) {
    state = DOOR_STOPPED_MID;
    logDoorEvent("Stopped Mid");
  }

  static uint32_t lastStatusMs = 0;
#if LOG_DOOR_HEARTBEAT
  if ((now - lastStatusMs) >= 5000UL) {
    lastStatusMs = now;
    bool moving = (state == DOOR_MOVING_OPEN || state == DOOR_MOVING_CLOSE || state == DOOR_STOPPING);
    Serial.printf("[DOOR] %-16s | State: %-12s | Dir: %-5s | Duty: %3u | Move: %lu ms\n",
                  "Heartbeat",
                  doorStateName(state),
                  doorDirName(lastDir),
                  (unsigned)motorDuty,
                  (unsigned long)(moving ? (now - moveStartMs) : 0UL));
  }
#endif

  if (btn.wasShortPressed()) handleButton();
}
