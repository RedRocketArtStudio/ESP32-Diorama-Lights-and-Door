// ============================================================
// FALLOUT WALL LAMP + DOOR MODULE
// Firmware: Stage 5 v5.0.0-LD-S2.4 Samsung 35E SOC Telemetry
//
// Board profile in Arduino IDE:
// ESP32S3 Dev Module
// Flash: 4MB | PSRAM: Disabled
// USB CDC On Boot: Enabled
//
// REVISION HISTORY:
// v1.0.0
// - Initial ESP32-S3 migration from the previous Arduino-based lamp controller.
// - Basic WS2812 wall lamp output added.
// - Local button control introduced for OFF and WARM modes.
//
// v2.0.0
// - ESP-NOW transport layer added for audio trigger delivery.
// - Peer initialization, send callback registration and packed wire message introduced.
// - Main lamp state transmission path separated from local LED rendering.
//
// v2.1.0
// - TX state machine added with in-flight tracking.
// - Retry scheduling, deferred send handling and heartbeat recovery introduced.
// - Static assertions added for wire protocol integrity.
//
// v2.6.6
// - Warm mode startup flicker stabilized.
// - Alarm mode and OFF mode handling finalized.
// - Startup self-test and boot banner format aligned with monitored builds.
//
// v4.0.1
// - Door subsystem integrated into the same firmware package.
// - Shared radio transport multiplexed between lamp and door sources.
// - Door callback path connected to the main radio queue.
//
// v4.0.6
// - Send callback session logging improved.
// - Serial monitor output reformatted for field diagnostics.
// - ACK monitoring added for sent packets.
//
// v4.0.7
// - Door/audio contract migrated to the dedicated 5-event model.
// - Door actions now use OPEN, CLOSE, OPENED, CLOSED and STOPPED.
// - Self-check updated for the new door action constants.
//
// v4.0.8
// - Door queue upgraded to store per-item retry counters.
// - Heartbeat baseline initialized during ESP-NOW startup.
// - Door API transition guards tightened for safer state changes.
// - Minimal changelog blocks restored for Arduino IDE users.
//
// v4.0.9
// - Door API_FAIL drop threshold fixed to match configured retry limit exactly.
// - Full changelog detail restored for Arduino IDE transparency.
// - Final QA pass focused on transport edge cases and release traceability.
//
// v4.2.3 Safety-Docs-PWM-QA
// - Documented NC-to-GND door limit switch contract: pressed limit reads HIGH.
// - Restored dual-limit conflict guard in door setup and runtime loop.
// - Reworked DOOR_ERROR recovery so a button press validates switches first.
// - Added ESP-NOW txInFlight watchdog to recover from missing send callbacks.
// - Added DRV8833 PWM soft-start and duty-cycle limit in door_controller.h.
// - Documented INA219 as telemetry-only stage before automatic protection.
// - Documented DOOR_ACT_* 5-event model as an intentional protocol change.
// - Removed unused timeReached() helper from the main firmware.
//
// v4.2.4 Log-Cleanup-FastDoor
// - Centralized runtime log flags added in project_config.h.
// - Routine ESP-NOW telemetry disabled by default; boot MAC and network errors preserved.
// - Lamp mode and warm boot event logs preserved through LOG_LAMP_EVENTS.
// - INA219 monitoring disabled by config until the sensor is physically installed.
// - Door PWM profile changed to short soft-start followed by faster cruise duty.
// - Door PWM diagnostics updated to print DutyStart, DutyCruise and SoftStart values.
//
// v4.3.0 Terminal-v2-Status-Command-Bridge - 2026-06-26
// - Preserved existing legacy WireEventMsg v1 TX flow to Radio/Audio Server for SFX/event playback.
// - Added Terminal v2 CommandMsg RX from Fallout Central Terminal.
// - Added Terminal v2 LampsDoorsStatusMsg TX to Fallout Central Terminal.
// - Added periodic v2 status heartbeat and immediate status after lamp/door events.
// - Added TX_V2_STATUS owner so v2 status ACKs cannot be misread as legacy lamp/door ACKs.
// - Preserved packet sizes: WireEventMsg=5, CommandMsg=8, LampsDoorsStatusMsg=12.
//
// v4.3.1 Terminal-v2-Status-Command-Bridge-Fix1 - 2026-06-26
// - Rechecked against door_controller.h, lamp_controller.h, power_monitor.h and project_config.h.
// - Mapped remote door commands to _door::startOpen(), _door::startClose(), _door::enterStopping().
// - Added door state synchronization from _door::state for initial and periodic v2 status.
// - Added INA219 telemetry bridge from powerGetStatus() into v2 flags, busVoltageMv and currentMa.
// - Kept batteryPercent as ROBCO_BATTERY_PERCENT_UNKNOWN until a real battery percentage source exists.
// - Kept legacy one-shot/continuous Radio SFX event behavior intact; v2 status remains Terminal app_state truth only.
//
// v4.3.2 Terminal-v2-Command-Dispatch-Fix1 - 2026-06-26
// - Rejected ambiguous ROBCO_TARGET_LAMPS_DOORS command target.
// - Required precise command targets: ROBCO_TARGET_LIGHTS or ROBCO_TARGET_DOOR.
// - Prevented commandId=1 ambiguity between SET_LAMP_MODE and DOOR_OPEN.
// - Kept LOW_BATTERY unset when no real battery percentage source exists.
//
// v4.4.0 Terminal-v2-Intent-Control-Bridge - 2026-06-26
// - Updated module to frozen protocol v0.3.1 intent contract.
// - Added ROBCO_CMD_LIGHT_INTENT handling: MAIN_PRESS equals short wall-button press, ALARM_PRESS equals long wall-button press.
// - Added ROBCO_CMD_DOOR_INTENT handling: BUTTON_PRESS equals physical door button press via _door::handleButton().
// - Kept explicit SET_LAMP_MODE and DOOR_OPEN/CLOSE/STOP as service/debug commands.
// - Added dirty v2 status flag so event-driven status is not lost while a legacy packet is in flight.
// - Added ROBCO_LEGACY_V1_TX_ENABLED compile flag; default remains enabled during Radio migration.
// - Preserved legacy v1 WireEventMsg TX for current Radio SFX compatibility.

// v5.0.0-LD-P1 - Stage 5 Shared Protocol Contract
// - Added the shared app_espnow_protocol.h contract.
// - Removed duplicate local V2 constants and packet structures.
// - Preserved V2 Terminal state/control behavior.
// - Preserved V1 Audio Server SFX event behavior.
// - Preserved local Lamp/Door state machines and all hardware behavior.
// - Preserved packet layouts: 5, 8, 12 and 17 bytes.

// v5.0.0-LD-S2 - Diagnostic Safety Watchdog
// - Documented three intermittent first-cycle Door runaway incidents.
// - Recorded simultaneous loss of local STOP, directional limit processing and
//   290 mA overcurrent processing while hardware motor PWM remained active.
// - Recorded normal recovery after battery power-cycle.
// - Did not classify the 15-second movement timeout as failed because battery
//   power was removed before the timeout elapsed.
// - Preserved the physically tested immediate 290 mA overcurrent trip.
// - Corrected ESP-NOW send callback queue use for Wi-Fi task context.
// - Added a 20 ms timeout to the dedicated INA219 TwoWire bus.
// - Prioritized doorLoop() before command handling and I2C telemetry.
// - Forced both DRV8833 input pins LOW at the first point in setup().
// - Added a 2000 ms Task Watchdog for Arduino loop-task liveness.
// - Added boot indication: red=WDT, yellow=brownout, purple=panic.
// - Preserved corrected physical Door direction and limit mapping.
// - Preserved V2 state/control and V1 Audio SFX event architecture.
// - Classified this build as diagnostic safety firmware, not frozen firmware.

// v5.0.0-LD-S2.1 - Diagnostic Fault Capture rev D
// - Added independent core-0 loop safety monitor: WARN 500 ms, motor cut and
//   restart 1500 ms.
// - Added persistent RTC breadcrumb for monitor/WDT/panic/brownout resets.
// - Recorded current and last-completed stages, Door state/direction, raw
//   button/limits, pre-cut PWM duty, voltage/current and INA sample age.
// - Split transport diagnostics into TX ACK, TX watchdog, Lamp TX, Door TX,
//   heartbeat and V2 status stages.
// - Added movement trace at 4 lines/s and slow-stage reports over 20 ms.
// - Preserved immediate tested 290 mA trip, Door logic, V1 and V2.

// v5.0.0-LD-S2.2 - Obstacle Auto Backoff
// - Set the tested Door overcurrent threshold to 290 mA.
// - Added automatic obstacle response: immediate stop, 150 ms bridge dead-time,
//   then one controlled 700 ms movement at PWM duty 190 in the opposite
//   direction (values tuned and validated on hardware).

// - Added absolute limit priority before and during automatic backoff.
// - Added repeat-overcurrent abort during backoff; no second reversal occurs.
// - Blocked local and V2 Door commands during the automatic sequence.
// - Kept the Door in ERROR after backoff; explicit validated recovery remains
//   required before normal operation can continue.
// - Preserved rev-D diagnostics, core-0 safety monitor, V1/V2 architecture and
//   frozen packet sizes.

// v5.0.0-LD-S2.3 - Start Guards + Battery Calibration Log
// - door_controller.h v1.9.4: no PWM start toward an already active limit;
//   dual-limit conflict blocks every start.
// - door_controller.h v1.9.5: ERROR log reason distinguishes Dual Limit and
//   Timeout; header GPIO comments corrected to the verified mapping.
// - power_monitor.h: periodic [PWR] Telemetry print disabled by default;
//   Health voltage warning aligned to the 1S Li-ion battery line (3.40 V).
// - Added temporary BATLOG CSV output (60 s) for discharge characterization.
// - Door movement trace intentionally kept enabled for fault capture.
// - Protection values, V1/V2 and packet sizes unchanged.

// v5.0.0-LD-S2.4 - Samsung 35E SOC Telemetry
// - Calibrated local SOC from the production Samsung INR18650-35E discharge.
// - Measured 3028.714 mAh and 14 h 38 min in the real WARM-load system test.
// - Added filtered, monotonic and slew-limited battery percentage calculation.
// - Added V2 BATTERY_VALID and LOW_BATTERY status flags.
// - Disabled the temporary battery calibration CSV logger.
// - Preserved 290 mA Door trip, 150 ms dead-time, 700 ms / duty 190 backoff,
//   rev-D diagnostics, core-0 safety monitor, V1/V2 and packet sizes.


// ============================================================

#include "project_config.h"
#include <Arduino.h>
#include "app_espnow_protocol.h"
#include <FastLED.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include "door_controller.h"
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_rom_sys.h>


#define PIN_I2C_SDA 11
#define PIN_I2C_SCL 12

#define PIN_WS2812_DIN 4
#define PIN_BTN_WALL 5
#define NUM_LEDS 2
#define LED_TYPE WS2812B
#define COLOR_ORDER GRB

#ifndef ROBCO_LEGACY_V1_TX_ENABLED
#define ROBCO_LEGACY_V1_TX_ENABLED 1
#endif

#ifndef ROBCO_V2_COMMAND_RX_LOG_ENABLED
#define ROBCO_V2_COMMAND_RX_LOG_ENABLED 1
#endif

CRGB leds[NUM_LEDS];

#include "lamp_controller.h"
#include "power_monitor.h"
bool gSelfTestOk = true;

// ============================================================
// SHARED DUAL-PLANE WIRE CONTRACT
// V2 = Terminal state/control; V1 = Audio Server SFX events.
// ============================================================
// V1 is intentionally retained as the module-to-Audio-Server SFX event plane.
// V2 remains the Terminal state/control and telemetry plane.

static const uint8_t MSG_VERSION = ROBCO_PROTO_VERSION_LEGACY;
static const uint8_t SRC_WALL_LAMP = ROBCO_SRC_WALLLAMP;
static const uint8_t SRC_DOOR = ROBCO_SRC_DOOR;

static_assert(MSG_VERSION == 1U, "MSG_VERSION drift");
static_assert(SRC_WALL_LAMP == 2U, "SRC_WALL_LAMP drift");
static_assert(SRC_DOOR == 3U, "SRC_DOOR drift");
static_assert(ACT_ON == 1U, "ACT_ON drift");
static_assert(ACT_OFF == 2U, "ACT_OFF drift");
static_assert(DOOR_ACT_OPEN == 3U, "DOOR_ACT_OPEN drift");
static_assert(DOOR_ACT_CLOSE == 4U, "DOOR_ACT_CLOSE drift");
static_assert(DOOR_ACT_OPENED == 5U, "DOOR_ACT_OPENED drift");
static_assert(DOOR_ACT_CLOSED == 6U, "DOOR_ACT_CLOSED drift");
static_assert(DOOR_ACT_STOPPED == 7U, "DOOR_ACT_STOPPED drift");

static_assert(sizeof(WireEventMsg) == 5, "WireEventMsg layout drift");
static_assert(sizeof(CommandMsg) == 8, "CommandMsg layout drift");
static_assert(sizeof(LampsDoorsStatusMsg) == 12,
              "LampsDoorsStatusMsg layout drift");
static_assert(sizeof(RadioStatusMsg) == 17,
              "RadioStatusMsg layout drift");

// ============================================================
// TRANSPORT CONFIG
// ============================================================
static const uint32_t SEND_COOLDOWN_MS = 250;
static const uint32_t RETRY_COOLDOWN_MS = 1200;
static const uint32_t HEARTBEAT_MS = 4000;
static const uint8_t MAX_RETRIES = 3;
static const uint8_t MAX_API_RETRIES = 3;
static const uint32_t DOOR_SEND_COOLDOWN_MS = 50;
static const uint8_t MAX_DOOR_RETRIES = 3;
static const uint8_t MAX_DOOR_API_RETRIES = 3;
static const uint32_t TX_INFLIGHT_TIMEOUT_MS = 2000;
static const uint32_t ROBCO_V2_STATUS_HEARTBEAT_MS = 1000;
static const uint8_t ROBCO_V2_RX_QUEUE_DEPTH = 8;

enum TxOwner : uint8_t { TX_NONE = 0, TX_LAMP = 1, TX_DOOR = 2, TX_V2_STATUS = 3 };

struct NetState {
  bool espNowReady = false;
  QueueHandle_t cbQueue = nullptr;
  bool confirmedActive = false;
  uint8_t confirmedMode = (uint8_t)MODE_OFF;
  uint32_t lastConfirmedMs = 0;
  bool txInFlight = false;
  TxOwner ownerInFlight = TX_NONE;
  bool pendingActive = false;
  uint8_t pendingMode = (uint8_t)MODE_OFF;
  uint8_t pendingSeq = 0;
  bool deferredPending = false;
  bool resendPending = false;
  uint8_t retryCount = 0;
  uint32_t lastAttemptMs = 0;
  uint8_t apiRetryCount = 0;
};

NetState netState;
static uint8_t RADIO_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct DoorTxItem {
  uint8_t action;
  uint8_t seq;
  uint8_t retryCount;
  uint8_t apiRetryCount;
};

static DoorTxItem doorTxQueue[8];
static uint8_t doorTxHead = 0;
static uint8_t doorTxTail = 0;
static uint8_t seqDoor = 0;
static uint32_t doorLastAttemptMs = 0;
static DoorTxItem doorPending = {0, 0, 0, 0};

static QueueHandle_t gRobcoV2RxQueue = nullptr;
static uint8_t gRobcoV2StatusSeq = 0;
static bool gRobcoV2CommandSeqInit = false;
static uint8_t gRobcoV2LastCommandSeq = 0;
static uint32_t gRobcoV2LastStatusMs = 0;
static bool gRobcoV2StatusDirty = false;
static bool gRobcoV2StatusForceLog = false;
static uint8_t gRobcoDoorWireState = ROBCO_DOOR_STATE_UNKNOWN;
static uint32_t gRobcoV2RxOk = 0;
static uint32_t gRobcoV2RxDup = 0;
static uint32_t gRobcoV2RxBad = 0;
static uint32_t gRobcoV2TxStatusOk = 0;
static uint32_t gRobcoV2TxStatusFail = 0;

// Forward declarations to avoid Arduino prototype surprises.
void queueDoorEvent(uint8_t action);
static bool robcoSendV2Status(bool forceLog = false);
static void robcoRequestV2Status(bool forceLog = false);
static void robcoPumpV2Status();
static void robcoSyncDoorWireStateFromController();
static bool robcoDoorCommandOpen();
static bool robcoDoorCommandClose();
static bool robcoDoorCommandStop();

// ============================================================
// v2 STATUS / MAPPING HELPERS
// ============================================================
static uint8_t robcoLampModeFromLocal() {
  LampMode mode = lampGetMode();
  if (mode == MODE_WARM) return ROBCO_LAMP_MODE_WARM;
  if (mode == MODE_ALARM) return ROBCO_LAMP_MODE_ALARM;
  if (mode == MODE_OFF) return ROBCO_LAMP_MODE_OFF;
  return ROBCO_LAMP_MODE_UNKNOWN;
}

static void robcoUpdateDoorWireStateFromLegacyAction(uint8_t action) {
  switch (action) {
    case DOOR_ACT_OPEN: gRobcoDoorWireState = ROBCO_DOOR_STATE_OPENING; break;
    case DOOR_ACT_CLOSE: gRobcoDoorWireState = ROBCO_DOOR_STATE_CLOSING; break;
    case DOOR_ACT_OPENED: gRobcoDoorWireState = ROBCO_DOOR_STATE_OPEN; break;
    case DOOR_ACT_CLOSED: gRobcoDoorWireState = ROBCO_DOOR_STATE_CLOSED; break;
    case DOOR_ACT_STOPPED: gRobcoDoorWireState = ROBCO_DOOR_STATE_STOPPED; break;
    default: break;
  }
}

static void robcoSyncDoorWireStateFromController() {
  switch (_door::state) {
    case DOOR_CLOSED: gRobcoDoorWireState = ROBCO_DOOR_STATE_CLOSED; break;
    case DOOR_OPEN: gRobcoDoorWireState = ROBCO_DOOR_STATE_OPEN; break;
    case DOOR_MOVING_OPEN: gRobcoDoorWireState = ROBCO_DOOR_STATE_OPENING; break;
    case DOOR_MOVING_CLOSE: gRobcoDoorWireState = ROBCO_DOOR_STATE_CLOSING; break;
    case DOOR_STOPPING:
    case DOOR_STOPPED_MID: gRobcoDoorWireState = ROBCO_DOOR_STATE_STOPPED; break;
    case DOOR_ERROR: gRobcoDoorWireState = ROBCO_DOOR_STATE_ERROR; break;
    case DOOR_UNKNOWN:
    default: gRobcoDoorWireState = ROBCO_DOOR_STATE_UNKNOWN; break;
  }
}

static uint16_t robcoVoltageToMv(float volts) {
  if (!isfinite(volts) || volts <= 0.0f) return 0U;
  float mv = volts * 1000.0f;
  if (mv > 65535.0f) return 65535U;
  return (uint16_t)(mv + 0.5f);
}

static int16_t robcoCurrentToMa(float currentMa) {
  if (!isfinite(currentMa)) return 0;
  if (currentMa > 32767.0f) return 32767;
  if (currentMa < -32768.0f) return -32768;
  return (int16_t)(currentMa >= 0.0f ? currentMa + 0.5f : currentMa - 0.5f);
}

// ============================================================
// STAGE 5 P1 - DOOR OVERCURRENT PROTECTION
// ============================================================

static const float DOOR_OVERCURRENT_TRIP_MA = 290.0f;

static const uint32_t DOOR_BACKOFF_DEADTIME_MS = 150UL;
static const uint32_t DOOR_BACKOFF_RUN_MS = 700UL;
static const uint8_t DOOR_BACKOFF_DUTY = 190U;

enum DoorBackoffPhase : uint8_t {
  DOOR_BACKOFF_IDLE = 0,
  DOOR_BACKOFF_WAIT,
  DOOR_BACKOFF_RUNNING
};

static bool gDoorOvercurrentLatched = false;
static uint32_t gDoorOvercurrentLastSampleMs = 0;
static DoorDirection gDoorOvercurrentDir = DDIR_NONE;
static DoorBackoffPhase gDoorBackoffPhase = DOOR_BACKOFF_IDLE;
static DoorDirection gDoorBackoffDirection = DDIR_NONE;
static uint32_t gDoorBackoffPhaseStartMs = 0U;

static bool robcoDoorBackoffActive() {
  return gDoorBackoffPhase != DOOR_BACKOFF_IDLE;
}

static bool robcoDoorClosedLimitRaw() {
  return digitalRead(PIN_DOOR_SW1) == DOOR_LIMIT_ACTIVE;
}

static bool robcoDoorOpenLimitRaw() {
  return digitalRead(PIN_DOOR_SW2) == DOOR_LIMIT_ACTIVE;
}

static bool robcoDoorBackoffLimitBlocked() {
  const bool closedActive = robcoDoorClosedLimitRaw();
  const bool openActive = robcoDoorOpenLimitRaw();

  if (closedActive && openActive) return true;
  if (gDoorBackoffDirection == DDIR_CLOSE && closedActive) return true;
  if (gDoorBackoffDirection == DDIR_OPEN && openActive) return true;
  return false;
}

static void robcoFinishDoorBackoff(const char* reason) {
  _door::motorStop();
  gDoorBackoffPhase = DOOR_BACKOFF_IDLE;
  gDoorBackoffDirection = DDIR_NONE;
  gDoorBackoffPhaseStartMs = 0U;

  // Keep the fault latched. The first button press performs only the existing
  // validated ERROR recovery; it does not start normal movement immediately.
  _door::state = DOOR_ERROR;

  Serial.printf(
    "[DOOR PWR] BACKOFF END | Reason:%s | Final:ERROR\n",
    reason
  );

  robcoSyncDoorWireStateFromController();
  robcoRequestV2Status(true);
}

static void robcoBeginDoorBackoff(DoorDirection jamDirection,
                                  float currentMa) {
  // Immediate safety action.
  _door::motorStop();

  gDoorOvercurrentLatched = true;
  gDoorOvercurrentDir = jamDirection;
  gDoorBackoffDirection =
      (jamDirection == DDIR_OPEN) ? DDIR_CLOSE : DDIR_OPEN;
  gDoorBackoffPhase = DOOR_BACKOFF_WAIT;
  gDoorBackoffPhaseStartMs = millis();

  // ERROR blocks the normal Door state machine during the automatic sequence.
  _door::state = DOOR_ERROR;

  if (!_door::stopEventSent && _door::onDoorEvent) {
    _door::onDoorEvent(DOOR_ACT_STOPPED);
    _door::stopEventSent = true;
  }

  Serial.printf(
    "[DOOR PWR] OVERCURRENT TRIP | Dir:%s | I:%.1f mA | Limit:%.1f mA\n",
    doorDirName(jamDirection),
    currentMa,
    DOOR_OVERCURRENT_TRIP_MA
  );
  Serial.printf(
    "[DOOR PWR] BACKOFF WAIT | Reverse:%s | DeadTime:%lu ms\n",
    doorDirName(gDoorBackoffDirection),
    (unsigned long)DOOR_BACKOFF_DEADTIME_MS
  );

  robcoSyncDoorWireStateFromController();
  robcoRequestV2Status(true);
}

static void robcoServiceDoorBackoff() {
  if (!robcoDoorBackoffActive()) return;

  const uint32_t now = millis();

  // The limit in the requested reverse direction has absolute priority.
  // SW1 is CLOSED; SW2 is OPEN in the current controller mapping.
  if (robcoDoorBackoffLimitBlocked()) {
    Serial.printf(
      "[DOOR PWR] BACKOFF BLOCKED | Reverse:%s | CL:%u OP:%u\n",
      doorDirName(gDoorBackoffDirection),
      (unsigned)robcoDoorClosedLimitRaw(),
      (unsigned)robcoDoorOpenLimitRaw()
    );
    robcoFinishDoorBackoff("LIMIT");
    return;
  }

  if (gDoorBackoffPhase == DOOR_BACKOFF_WAIT) {
    if ((uint32_t)(now - gDoorBackoffPhaseStartMs) <
        DOOR_BACKOFF_DEADTIME_MS) {
      return;
    }

    // Recheck immediately before energizing the reverse direction.
    if (robcoDoorBackoffLimitBlocked()) {
      robcoFinishDoorBackoff("LIMIT_BEFORE_START");
      return;
    }

    if (gDoorBackoffDirection == DDIR_OPEN) {
      _door::motorApplyOpen(DOOR_BACKOFF_DUTY);
    } else if (gDoorBackoffDirection == DDIR_CLOSE) {
      _door::motorApplyClose(DOOR_BACKOFF_DUTY);
    } else {
      robcoFinishDoorBackoff("INVALID_DIRECTION");
      return;
    }

    _door::motorDuty = DOOR_BACKOFF_DUTY;
    _door::motorTargetDuty = DOOR_BACKOFF_DUTY;
    gDoorBackoffPhase = DOOR_BACKOFF_RUNNING;
    gDoorBackoffPhaseStartMs = now;

    Serial.printf(
      "[DOOR PWR] BACKOFF START | Reverse:%s | Duty:%u | Time:%lu ms\n",
      doorDirName(gDoorBackoffDirection),
      (unsigned)DOOR_BACKOFF_DUTY,
      (unsigned long)DOOR_BACKOFF_RUN_MS
    );
    return;
  }

  if (gDoorBackoffPhase != DOOR_BACKOFF_RUNNING) {
    robcoFinishDoorBackoff("INVALID_PHASE");
    return;
  }

#if POWER_MONITOR_ENABLED
  const _power::PowerStatus& power = powerGetStatus();

  // Only a new INA219 sample may trigger the repeat-overcurrent abort.
  if (power.sensorReady &&
      power.sampleValid &&
      power.lastSampleMs != gDoorOvercurrentLastSampleMs) {
    gDoorOvercurrentLastSampleMs = power.lastSampleMs;
    const float currentMa = fabsf(power.current_mA);

    if (currentMa >= DOOR_OVERCURRENT_TRIP_MA) {
      Serial.printf(
        "[DOOR PWR] BACKOFF ABORT | Repeat overcurrent:%.1f mA\n",
        currentMa
      );
      robcoFinishDoorBackoff("REPEAT_OVERCURRENT");
      return;
    }
  }
#endif

  if ((uint32_t)(now - gDoorBackoffPhaseStartMs) >=
      DOOR_BACKOFF_RUN_MS) {
    robcoFinishDoorBackoff("COMPLETE");
  }
}

static bool robcoDoorMotorIsMoving() {
  return _door::state == DOOR_MOVING_OPEN ||
         _door::state == DOOR_MOVING_CLOSE;
}

static void robcoPumpDoorOvercurrentProtection() {
#if POWER_MONITOR_ENABLED
  const _power::PowerStatus& power = powerGetStatus();

  // During WAIT/RUNNING, this sequence exclusively owns the motor outputs.
  if (robcoDoorBackoffActive()) {
    robcoServiceDoorBackoff();
    return;
  }

  // Existing explicit ERROR recovery remains unchanged. If no end limit
  // validates the position, UNKNOWN becomes STOPPED_MID and preserves the fault
  // direction, so the next later press continues away from the obstacle.
  if (gDoorOvercurrentLatched && _door::state != DOOR_ERROR) {
    gDoorOvercurrentLatched = false;
    gDoorOvercurrentLastSampleMs = power.lastSampleMs;

    if (_door::state == DOOR_UNKNOWN &&
        gDoorOvercurrentDir != DDIR_NONE) {
      _door::state = DOOR_STOPPED_MID;
      _door::lastDir = gDoorOvercurrentDir;

      Serial.printf(
        "[DOOR PWR] Safe recovery | State:STOPPED_MID | FaultDir:%s | "
        "Next press:REVERSE\n",
        doorDirName(gDoorOvercurrentDir)
      );
    } else {
      Serial.printf(
        "[DOOR PWR] Recovery kept validated state | State:%s | FaultDir:%s\n",
        doorStateName(_door::state),
        doorDirName(gDoorOvercurrentDir)
      );
    }

    gDoorOvercurrentDir = DDIR_NONE;

    Serial.println(
      "[DOOR PWR] Overcurrent latch cleared by explicit Door recovery."
    );

    robcoSyncDoorWireStateFromController();
    robcoRequestV2Status(true);
  }

  if (!robcoDoorMotorIsMoving()) return;
  if (!power.sensorReady || !power.sampleValid) return;
  if (power.lastSampleMs == gDoorOvercurrentLastSampleMs) return;

  gDoorOvercurrentLastSampleMs = power.lastSampleMs;
  const float currentMa = fabsf(power.current_mA);
  if (currentMa < DOOR_OVERCURRENT_TRIP_MA) return;

  const DoorDirection jamDirection = _door::lastDir;
  if (jamDirection != DDIR_OPEN && jamDirection != DDIR_CLOSE) {
    _door::motorStop();
    _door::state = DOOR_ERROR;
    gDoorOvercurrentLatched = true;
    gDoorOvercurrentDir = DDIR_NONE;

    Serial.println(
      "[DOOR PWR] OVERCURRENT | Backoff blocked: invalid direction"
    );

    robcoSyncDoorWireStateFromController();
    robcoRequestV2Status(true);
    return;
  }

  robcoBeginDoorBackoff(jamDirection, currentMa);
#else
  if (robcoDoorBackoffActive()) {
    robcoFinishDoorBackoff("POWER_MONITOR_DISABLED");
  }
  gDoorOvercurrentLatched = false;
  gDoorOvercurrentDir = DDIR_NONE;
#endif
}


static const char* robcoDoorStateName(uint8_t state) {
  switch (state) {
    case ROBCO_DOOR_STATE_CLOSED: return "CLOSED";
    case ROBCO_DOOR_STATE_OPENING: return "OPENING";
    case ROBCO_DOOR_STATE_OPEN: return "OPEN";
    case ROBCO_DOOR_STATE_CLOSING: return "CLOSING";
    case ROBCO_DOOR_STATE_STOPPED: return "STOPPED";
    case ROBCO_DOOR_STATE_ERROR: return "ERROR";
    default: return "UNKNOWN";
  }
}

static const char* robcoLampModeName(uint8_t mode) {
  switch (mode) {
    case ROBCO_LAMP_MODE_WARM: return "WARM";
    case ROBCO_LAMP_MODE_ALARM: return "ALARM";
    case ROBCO_LAMP_MODE_OFF: return "OFF";
    default: return "UNKNOWN";
  }
}

static const char* robcoCommandTargetName(uint8_t target) {
  switch (target) {
    case ROBCO_TARGET_LIGHTS: return "LIGHTS";
    case ROBCO_TARGET_DOOR: return "DOOR";
    case ROBCO_TARGET_LAMPS_DOORS: return "LAMPS_DOORS";
    default: return "UNKNOWN";
  }
}

static const char* robcoLightIntentName(uint8_t intent) {
  switch (intent) {
    case ROBCO_LIGHT_INTENT_MAIN_PRESS: return "MAIN_PRESS";
    case ROBCO_LIGHT_INTENT_ALARM_PRESS: return "ALARM_PRESS";
    default: return "UNKNOWN";
  }
}

static const char* robcoDoorIntentName(uint8_t intent) {
  switch (intent) {
    case ROBCO_DOOR_INTENT_BUTTON_PRESS: return "BUTTON_PRESS";
    default: return "UNKNOWN";
  }
}

static bool robcoDoorCommandOpen() {
  _door::startOpen();
  robcoSyncDoorWireStateFromController();
  return true;
}

static bool robcoDoorCommandClose() {
  _door::startClose();
  robcoSyncDoorWireStateFromController();
  return true;
}

static bool robcoDoorCommandStop() {
  _door::enterStopping();
  robcoSyncDoorWireStateFromController();
  return true;
}

static void robcoApplyLampModeCommand(uint8_t lampMode) {
  switch (lampMode) {
    case ROBCO_LAMP_MODE_WARM: lampForceMode(MODE_WARM); break;
    case ROBCO_LAMP_MODE_ALARM: lampForceMode(MODE_ALARM); break;
    case ROBCO_LAMP_MODE_OFF: lampForceMode(MODE_OFF); break;
    default:
      Serial.printf("[ROBCO V2] Lamp command ignored: unknown mode=%u\n", (unsigned)lampMode);
      break;
  }
}

static void robcoApplyLightIntent(uint8_t intent) {
#if ROBCO_V2_COMMAND_RX_LOG_ENABLED
  LampMode beforeMode = lampGetMode();
  LampMode beforePreAlarm = lampGetPreAlarmMode();
  Serial.printf(
    "[ROBCO V2] Light intent | Intent:%u(%s) Before:%s PreAlarm:%s\n",
    (unsigned)intent,
    robcoLightIntentName(intent),
    robcoLampModeName(robcoLampModeFromLocal()),
    (beforePreAlarm == MODE_WARM) ? "WARM" : "OFF"
  );
  (void)beforeMode;
#endif

  switch (intent) {
    case ROBCO_LIGHT_INTENT_MAIN_PRESS:
      // Equivalent to physical short wall-button press.
      if (lampGetMode() == MODE_OFF) {
        lampForceMode(MODE_WARM);
      } else if (lampGetMode() == MODE_WARM) {
        lampForceMode(MODE_OFF);
      }
      break;

    case ROBCO_LIGHT_INTENT_ALARM_PRESS:
      // Equivalent to physical long wall-button press.
      if (lampGetMode() != MODE_ALARM) {
        _lamp::preAlarmMode = (lampGetMode() == MODE_WARM) ? MODE_WARM : MODE_OFF;
        lampForceMode(MODE_ALARM);
      } else {
        LampMode restoreMode = (_lamp::preAlarmMode == MODE_WARM) ? MODE_WARM : MODE_OFF;
        lampForceMode(restoreMode);
      }
      break;

    default:
      Serial.printf("[ROBCO V2] Light intent ignored: %u\n", (unsigned)intent);
      break;
  }

#if ROBCO_V2_COMMAND_RX_LOG_ENABLED
  Serial.printf(
    "[ROBCO V2] Light intent result | After:%s PreAlarm:%s\n",
    robcoLampModeName(robcoLampModeFromLocal()),
    (lampGetPreAlarmMode() == MODE_WARM) ? "WARM" : "OFF"
  );
#endif
}


static void robcoApplyDoorIntent(uint8_t intent) {
#if ROBCO_V2_COMMAND_RX_LOG_ENABLED
  DoorState beforeState = _door::state;
  DoorDirection beforeDir = _door::lastDir;
  Serial.printf(
    "[ROBCO V2] Door intent | Intent:%u(%s) Before:%s Dir:%s\n",
    (unsigned)intent,
    robcoDoorIntentName(intent),
    doorStateName(beforeState),
    doorDirName(beforeDir)
  );
#endif

  switch (intent) {
    case ROBCO_DOOR_INTENT_BUTTON_PRESS:
      // Equivalent to physical door-button press.
      _door::handleButton();
      robcoSyncDoorWireStateFromController();
      break;

    default:
      Serial.printf("[ROBCO V2] Door intent ignored: %u\n", (unsigned)intent);
      break;
  }

#if ROBCO_V2_COMMAND_RX_LOG_ENABLED
  Serial.printf(
    "[ROBCO V2] Door intent result | After:%s Dir:%s Wire:%s(%u)\n",
    doorStateName(_door::state),
    doorDirName(_door::lastDir),
    robcoDoorStateName(gRobcoDoorWireState),
    (unsigned)gRobcoDoorWireState
  );
#endif
}

static void robcoFillPowerTelemetry(LampsDoorsStatusMsg &msg) {
  msg.flags = ROBCO_STATUS_FLAG_VALID;
  msg.batteryPercent = ROBCO_BATTERY_PERCENT_UNKNOWN;
  msg.busVoltageMv = 0U;
  msg.currentMa = 0;

#if POWER_MONITOR_ENABLED
  const _power::PowerStatus& power = powerGetStatus();
  if (power.sensorReady && power.sampleValid) {
    msg.flags |= ROBCO_STATUS_FLAG_INA219_VALID;
    msg.busVoltageMv = robcoVoltageToMv(
        power.avgBusVoltage_V > 0.0f
            ? power.avgBusVoltage_V
            : power.busVoltage_V
    );
    msg.currentMa = robcoCurrentToMa(
        power.avgCurrent_mA != 0.0f
            ? power.avgCurrent_mA
            : power.current_mA
    );

    if (powerBatteryPercentIsValid()) {
      msg.batteryPercent = powerGetBatteryPercent();
      msg.flags |= ROBCO_STATUS_FLAG_BATTERY_VALID;

      if (powerBatteryIsLow()) {
        msg.flags |= ROBCO_STATUS_FLAG_LOW_BATTERY;
      }
    }

    if (gDoorOvercurrentLatched || power.warnCurrent || power.warnPower) {
      msg.flags |= ROBCO_STATUS_FLAG_OVERCURRENT;
    }
  }
#endif
}

static bool robcoSendV2Status(bool forceLog) {
  if (!netState.espNowReady || netState.txInFlight) return false;

  robcoSyncDoorWireStateFromController();

  LampsDoorsStatusMsg msg{};
  msg.version = ROBCO_PROTO_VERSION_V2;
  msg.source = ROBCO_SRC_LAMPS_DOORS;
  msg.msgType = ROBCO_MSG_LAMPS_DOORS_STATUS;
  msg.lampMode = robcoLampModeFromLocal();
  msg.doorState = gRobcoDoorWireState;
  robcoFillPowerTelemetry(msg);
  msg.seq = gRobcoV2StatusSeq;

  esp_err_t rc = esp_now_send(RADIO_MAC, (const uint8_t*)&msg, sizeof(msg));
  if (rc == ESP_OK) {
    gRobcoV2StatusSeq++;
    gRobcoV2TxStatusOk++;
    netState.txInFlight = true;
    netState.ownerInFlight = TX_V2_STATUS;
    netState.lastAttemptMs = millis();
#if LOG_NET_TELEMETRY
    if (forceLog) {
      Serial.printf("[ROBCO V2] TX Status | Lamp:%s(%u) Door:%s(%u) Flags:0x%02X V:%umV I:%dmA Seq:%u\n",
                    robcoLampModeName(msg.lampMode), (unsigned)msg.lampMode,
                    robcoDoorStateName(msg.doorState), (unsigned)msg.doorState,
                    (unsigned)msg.flags, (unsigned)msg.busVoltageMv, (int)msg.currentMa, (unsigned)msg.seq);
    }
#else
    (void)forceLog;
#endif
    return true;
  }

  gRobcoV2TxStatusFail++;
#if LOG_NET_ERRORS
  Serial.printf("[ROBCO V2] TX Status | API_FAIL err=%d\n", (int)rc);
#endif
  return false;
}

static void robcoRequestV2Status(bool forceLog) {
  gRobcoV2StatusDirty = true;
  if (forceLog) gRobcoV2StatusForceLog = true;
#if ROBCO_V2_COMMAND_RX_LOG_ENABLED
  if (forceLog) {
    Serial.printf(
      "[ROBCO V2] Status requested | Lamp:%s Door:%s(%u) Dirty:%u\n",
      robcoLampModeName(robcoLampModeFromLocal()),
      robcoDoorStateName(gRobcoDoorWireState),
      (unsigned)gRobcoDoorWireState,
      (unsigned)gRobcoV2StatusDirty
    );
  }
#endif
}

static void robcoPumpV2Status() {
  if (!netState.espNowReady) return;

  bool heartbeatDue = ((millis() - gRobcoV2LastStatusMs) >= ROBCO_V2_STATUS_HEARTBEAT_MS);
  if (!(gRobcoV2StatusDirty || heartbeatDue)) return;
  if (netState.txInFlight) return;

  bool forceLog = gRobcoV2StatusForceLog;
  if (robcoSendV2Status(forceLog)) {
    gRobcoV2LastStatusMs = millis();
    gRobcoV2StatusDirty = false;
    gRobcoV2StatusForceLog = false;
  }
}

static void robcoProcessV2Command(const CommandMsg &cmd) {
  if (cmd.version != ROBCO_PROTO_VERSION_V2 || cmd.msgType != ROBCO_MSG_COMMAND || cmd.source != ROBCO_SRC_TERMINAL) {
    gRobcoV2RxBad++;
    return;
  }

  if (gRobcoV2CommandSeqInit && cmd.seq == gRobcoV2LastCommandSeq) {
    gRobcoV2RxDup++;
    return;
  }

  gRobcoV2CommandSeqInit = true;
  gRobcoV2LastCommandSeq = cmd.seq;
  gRobcoV2RxOk++;

  #if ROBCO_V2_COMMAND_RX_LOG_ENABLED
  Serial.printf(
    "[ROBCO V2] RX Command | Target:%u(%s) Cmd:%u Arg0:%u Arg1:%u Seq:%u\n",
    (unsigned)cmd.target,
    robcoCommandTargetName(cmd.target),
    (unsigned)cmd.commandId,
    (unsigned)cmd.arg0,
    (unsigned)cmd.arg1,
    (unsigned)cmd.seq
  );
#endif

  if (cmd.target == ROBCO_TARGET_LAMPS_DOORS) {
    gRobcoV2RxBad++;
    Serial.printf("[ROBCO V2] Command ignored | Ambiguous grouped target | Cmd:%u Arg0:%u Arg1:%u Seq:%u\n",
                  (unsigned)cmd.commandId, (unsigned)cmd.arg0, (unsigned)cmd.arg1, (unsigned)cmd.seq);
    return;
  }

  if (cmd.target == ROBCO_TARGET_LIGHTS) {
    if (cmd.commandId == ROBCO_CMD_LIGHT_INTENT) {
      robcoApplyLightIntent(cmd.arg0);
      robcoRequestV2Status(true);
      return;
    }

    if (cmd.commandId == ROBCO_CMD_SET_LAMP_MODE) {
      robcoApplyLampModeCommand(cmd.arg0);
      robcoRequestV2Status(true);
      return;
    }
  }

  if (cmd.target == ROBCO_TARGET_DOOR) {
    if (robcoDoorBackoffActive()) {
      Serial.printf(
        "[ROBCO V2] Door command ignored | Auto backoff active | Cmd:%u Seq:%u\n",
        (unsigned)cmd.commandId,
        (unsigned)cmd.seq
      );
      robcoRequestV2Status(true);
      return;
    }

    if (cmd.commandId == ROBCO_CMD_DOOR_INTENT) {
      robcoApplyDoorIntent(cmd.arg0);
      robcoRequestV2Status(true);
      return;
    }

    if (cmd.commandId == ROBCO_CMD_DOOR_OPEN) { robcoDoorCommandOpen(); robcoRequestV2Status(true); return; }
    if (cmd.commandId == ROBCO_CMD_DOOR_CLOSE) { robcoDoorCommandClose(); robcoRequestV2Status(true); return; }
    if (cmd.commandId == ROBCO_CMD_DOOR_STOP) { robcoDoorCommandStop(); robcoRequestV2Status(true); return; }
  }

  gRobcoV2RxBad++;
  Serial.printf("[ROBCO V2] Command ignored | Target:%u Cmd:%u Arg0:%u Arg1:%u Seq:%u\n",
                (unsigned)cmd.target, (unsigned)cmd.commandId, (unsigned)cmd.arg0, (unsigned)cmd.arg1, (unsigned)cmd.seq);
}

static void robcoPumpV2CommandRx() {
  if (!gRobcoV2RxQueue) return;
  CommandMsg cmd;
  uint8_t budget = 4;
  while (budget-- && xQueueReceive(gRobcoV2RxQueue, &cmd, 0) == pdTRUE) robcoProcessV2Command(cmd);
}

// ============================================================
// ESP-NOW CALLBACKS / INIT
// ============================================================
void onSendCb(const wifi_tx_info_t*, esp_now_send_status_t status) {
  if (!netState.cbQueue) return;
  // ESP-NOW callbacks run in Wi-Fi task context, not interrupt context.
  // Never wait here. The existing TX watchdog handles a missing record.
  (void)xQueueSend(netState.cbQueue, &status, 0);
}

void onRecvCb(const esp_now_recv_info_t*, const uint8_t* data, int len) {
  if (!gRobcoV2RxQueue || data == nullptr) return;
  if (len != (int)sizeof(CommandMsg)) return;

  CommandMsg cmd{};
  memcpy(&cmd, data, sizeof(cmd));
  xQueueSend(gRobcoV2RxQueue, &cmd, 0);
}

bool initEspNow() {
  netState.cbQueue = xQueueCreate(4, sizeof(esp_now_send_status_t));
  if (!netState.cbQueue) {
    Serial.println("[NET] Init | Status: FAIL | xQueueCreate()");
    return false;
  }

  gRobcoV2RxQueue = xQueueCreate(ROBCO_V2_RX_QUEUE_DEPTH, sizeof(CommandMsg));
  if (!gRobcoV2RxQueue) {
    Serial.println("[NET] Init | Status: FAIL | V2 xQueueCreate()");
    vQueueDelete(netState.cbQueue);
    netState.cbQueue = nullptr;
    return false;
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true, true);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[NET] Init | Status: FAIL | esp_now_init()");
    vQueueDelete(netState.cbQueue);
    vQueueDelete(gRobcoV2RxQueue);
    netState.cbQueue = nullptr;
    gRobcoV2RxQueue = nullptr;
    return false;
  }

  esp_now_register_send_cb(onSendCb);
  esp_now_register_recv_cb(onRecvCb);

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, RADIO_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("[NET] Init | Status: FAIL | esp_now_add_peer()");
    esp_now_deinit();
    vQueueDelete(netState.cbQueue);
    vQueueDelete(gRobcoV2RxQueue);
    netState.cbQueue = nullptr;
    gRobcoV2RxQueue = nullptr;
    return false;
  }

  netState.lastConfirmedMs = millis();
#if LOG_NET_BOOT
  Serial.print("[NET] Init | Status: READY | MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.println("[ROBCO V2] Command RX: READY | LampsDoorsStatus TX: READY | Intent mode: READY");
#endif
  return true;
}

// ============================================================
// LEGACY v1 TX — preserved during Radio migration
// ============================================================
static bool rawSendLamp() {
#if ROBCO_LEGACY_V1_TX_ENABLED
  if (!netState.espNowReady || !netState.cbQueue || netState.txInFlight) return false;

  WireEventMsg msg{};
  msg.version = MSG_VERSION;
  msg.source = SRC_WALL_LAMP;
  msg.action = (lampGetMode() != MODE_OFF) ? ACT_ON : ACT_OFF;
  msg.payload = (uint8_t)lampGetMode();
  msg.seq = ++netState.pendingSeq;

  esp_err_t rc = esp_now_send(RADIO_MAC, (uint8_t*)&msg, sizeof(msg));
  netState.lastAttemptMs = millis();
  if (rc != ESP_OK) {
    netState.apiRetryCount++;
    if (netState.apiRetryCount >= MAX_API_RETRIES) {
      netState.resendPending = false;
      netState.deferredPending = false;
      netState.apiRetryCount = 0;
      Serial.println("[NET] TX Lamp | Status: API_FAIL_3x | Pending cleared");
    } else {
      netState.resendPending = true;
      Serial.printf("[NET] TX Lamp | Status: API_FAIL | err=%d retry=%u\n", (int)rc, (unsigned)netState.apiRetryCount);
    }
    return false;
  }

  netState.apiRetryCount = 0;
  netState.txInFlight = true;
  netState.ownerInFlight = TX_LAMP;
  netState.pendingActive = (lampGetMode() != MODE_OFF);
  netState.pendingMode = (uint8_t)lampGetMode();
#if LOG_NET_TELEMETRY
  Serial.printf("[NET] TX Lamp | Src: LAMP | Act: %-4s | Seq: %3u | Mode: %u\n", msg.action == ACT_ON ? "ON" : "OFF", (unsigned)msg.seq, (unsigned)msg.payload);
#endif
  return true;
#else
  netState.confirmedActive = (lampGetMode() != MODE_OFF);
  netState.confirmedMode = (uint8_t)lampGetMode();
  netState.lastConfirmedMs = millis();
  netState.resendPending = false;
  netState.deferredPending = false;
  netState.retryCount = 0;
  return true;
#endif
}

static const char* doorActName(uint8_t a) {
  switch (a) {
    case DOOR_ACT_OPEN: return "OPEN";
    case DOOR_ACT_CLOSE: return "CLOSE";
    case DOOR_ACT_OPENED: return "OPENED";
    case DOOR_ACT_CLOSED: return "CLOSED";
    case DOOR_ACT_STOPPED: return "STOPPED";
    default: return "?";
  }
}

void queueDoorEvent(uint8_t action) {
  robcoUpdateDoorWireStateFromLegacyAction(action);

#if ROBCO_LEGACY_V1_TX_ENABLED
  uint8_t nextHead = (doorTxHead + 1) % 8;
  if (nextHead == doorTxTail) {
    Serial.printf("[NET] TX Door | Status: WARN | Queue full | Act: %u (%s) dropped\n", (unsigned)action, doorActName(action));
    robcoRequestV2Status(true);
    return;
  }
  doorTxQueue[doorTxHead].action = action;
  doorTxQueue[doorTxHead].seq = 0;
  doorTxQueue[doorTxHead].retryCount = 0;
  doorTxQueue[doorTxHead].apiRetryCount = 0;
  doorTxHead = nextHead;
  doorLastAttemptMs = 0;
#else
  (void)action;
#endif

  robcoRequestV2Status(true);
}

static bool rawSendDoor() {
#if ROBCO_LEGACY_V1_TX_ENABLED
  if (!netState.espNowReady || !netState.cbQueue || netState.txInFlight) return false;
  if (doorTxHead == doorTxTail) return false;

  DoorTxItem &item = doorTxQueue[doorTxTail];
  if (item.seq == 0) item.seq = ++seqDoor;

  WireEventMsg msg{};
  msg.version = MSG_VERSION;
  msg.source = SRC_DOOR;
  msg.action = item.action;
  msg.payload = 0;
  msg.seq = item.seq;

  esp_err_t rc = esp_now_send(RADIO_MAC, (uint8_t*)&msg, sizeof(msg));
  netState.lastAttemptMs = millis();
  if (rc != ESP_OK) {
    item.apiRetryCount++;
    Serial.printf("[NET] TX Door | Status: API_FAIL | Act: %u (%s) | Seq: %3u | Retry: %u\n", (unsigned)item.action, doorActName(item.action), (unsigned)item.seq, (unsigned)item.apiRetryCount);
    if (item.apiRetryCount >= MAX_DOOR_API_RETRIES) {
      Serial.printf("[NET] TX Door | Status: DROP_API | Act: %u (%s) | Seq: %3u\n", (unsigned)item.action, doorActName(item.action), (unsigned)item.seq);
      doorTxTail = (doorTxTail + 1) % 8;
    }
    return false;
  }

  item.apiRetryCount = 0;
  doorPending = item;
  netState.txInFlight = true;
  netState.ownerInFlight = TX_DOOR;
#if LOG_NET_TELEMETRY
  Serial.printf("[NET] TX Door | Src: DOOR | Act: %u (%-8s) | Seq: %3u | Retry: %u\n", (unsigned)msg.action, doorActName(msg.action), (unsigned)msg.seq, (unsigned)item.retryCount);
#endif
  return true;
#else
  return false;
#endif
}

void pumpTxState() {
  if (!netState.cbQueue) return;

  esp_now_send_status_t status;
  while (xQueueReceive(netState.cbQueue, &status, 0) == pdTRUE) {
    if (netState.ownerInFlight == TX_V2_STATUS) {
#if LOG_NET_TELEMETRY
      Serial.printf("[ROBCO V2] ACK Status | Result: %s\n", status == ESP_NOW_SEND_SUCCESS ? "OK" : "FAIL");
#endif
      netState.txInFlight = false;
      netState.ownerInFlight = TX_NONE;
      continue;
    }

    if (netState.ownerInFlight == TX_DOOR) {
      if (status != ESP_NOW_SEND_SUCCESS) {
#if LOG_NET_ERRORS
        Serial.printf("[NET] ACK Door | Seq: %3u | Result: FAIL\n", (unsigned)doorPending.seq);
#endif
      } else {
#if LOG_NET_TELEMETRY
        Serial.printf("[NET] ACK Door | Seq: %3u | Result: OK\n", (unsigned)doorPending.seq);
#endif
      }
      netState.txInFlight = false;
      netState.ownerInFlight = TX_NONE;

#if ROBCO_LEGACY_V1_TX_ENABLED
      if (doorTxHead != doorTxTail) {
        DoorTxItem &item = doorTxQueue[doorTxTail];
        if (status == ESP_NOW_SEND_SUCCESS) doorTxTail = (doorTxTail + 1) % 8;
        else {
          item.retryCount++;
          if (item.retryCount > MAX_DOOR_RETRIES) {
            Serial.printf("[NET] TX Door | Status: DROP_ACK | Act: %u (%s) | Seq: %3u\n", (unsigned)item.action, doorActName(item.action), (unsigned)item.seq);
            doorTxTail = (doorTxTail + 1) % 8;
          }
        }
      }
#endif
      continue;
    }

    if (netState.ownerInFlight != TX_LAMP) continue;

    netState.txInFlight = false;
    netState.ownerInFlight = TX_NONE;
    if (status != ESP_NOW_SEND_SUCCESS) {
#if LOG_NET_ERRORS
      Serial.printf("[NET] ACK Lamp | Seq: %3u | Result: FAIL | Retry: %u\n", (unsigned)netState.pendingSeq, (unsigned)netState.retryCount);
#endif
    } else {
#if LOG_NET_TELEMETRY
      Serial.printf("[NET] ACK Lamp | Seq: %3u | Result: OK | Retry: %u\n", (unsigned)netState.pendingSeq, (unsigned)netState.retryCount);
#endif
    }

    if (status == ESP_NOW_SEND_SUCCESS) {
      netState.confirmedActive = netState.pendingActive;
      netState.confirmedMode = netState.pendingMode;
      netState.lastConfirmedMs = millis();
      netState.retryCount = 0;
      netState.apiRetryCount = 0;

      bool nowActive = (lampGetMode() != MODE_OFF);
      bool stateMatch = (netState.confirmedActive == nowActive && netState.confirmedMode == (uint8_t)lampGetMode());
      if (stateMatch) {
        netState.resendPending = false;
        netState.deferredPending = false;
      } else {
        netState.retryCount++;
        if (netState.retryCount <= MAX_RETRIES) netState.resendPending = true;
        else { netState.resendPending = false; netState.retryCount = 0; }
      }
    } else {
      netState.retryCount++;
      if (netState.retryCount <= MAX_RETRIES) netState.resendPending = true;
      else { netState.resendPending = false; netState.retryCount = 0; }
    }
  }
}

void pumpTxWatchdog() {
  if (!netState.txInFlight) return;
  if ((millis() - netState.lastAttemptMs) < TX_INFLIGHT_TIMEOUT_MS) return;

  TxOwner stuckOwner = netState.ownerInFlight;
  Serial.printf("[NET] TX Watchdog | Status: TIMEOUT | Owner: %u | Pending recovered\n", (unsigned)stuckOwner);

  netState.txInFlight = false;
  netState.ownerInFlight = TX_NONE;

  if (stuckOwner == TX_V2_STATUS) return;
  if (stuckOwner == TX_LAMP) { netState.resendPending = true; return; }

#if ROBCO_LEGACY_V1_TX_ENABLED
  if (stuckOwner == TX_DOOR && doorTxHead != doorTxTail) {
    DoorTxItem &item = doorTxQueue[doorTxTail];
    item.retryCount++;
    if (item.retryCount > MAX_DOOR_RETRIES) {
      Serial.printf("[NET] TX Door | Status: DROP_WATCHDOG | Act: %u (%s) | Seq: %3u\n", (unsigned)item.action, doorActName(item.action), (unsigned)item.seq);
      doorTxTail = (doorTxTail + 1) % 8;
    }
  }
#endif
}

void pumpLampTxState() {
  if (netState.txInFlight) return;
  uint32_t elapsed = millis() - netState.lastAttemptMs;

  if (netState.deferredPending && elapsed >= SEND_COOLDOWN_MS) {
    netState.deferredPending = false;
    netState.resendPending = false;
    netState.retryCount = 0;
    rawSendLamp();
    return;
  }

  if (netState.resendPending && elapsed >= RETRY_COOLDOWN_MS) rawSendLamp();
}

void emitStateIfChanged() {
  LampMode currentMode = lampGetMode();
  bool logicalActive = (currentMode != MODE_OFF);

  if (logicalActive == netState.confirmedActive && (uint8_t)currentMode == netState.confirmedMode) {
    netState.resendPending = false;
    netState.deferredPending = false;
    return;
  }

  if (netState.txInFlight || (millis() - netState.lastAttemptMs) < SEND_COOLDOWN_MS) {
    netState.deferredPending = true;
    return;
  }

  netState.resendPending = false;
  netState.deferredPending = false;
  netState.retryCount = 0;
  rawSendLamp();
}

void pumpHeartbeat() {
#if ROBCO_LEGACY_V1_TX_ENABLED
  if (!netState.espNowReady) return;
  if (netState.txInFlight) return;
  if (netState.resendPending) return;
  if (netState.deferredPending) return;

  if ((millis() - netState.lastConfirmedMs) >= HEARTBEAT_MS) {
#if LOG_NET_TELEMETRY
    Serial.printf("[NET] Heartbeat | LastConfirmed: %lu ms ago\n", (unsigned long)(millis() - netState.lastConfirmedMs));
#endif
    rawSendLamp();
  }
#endif
}

void pumpDoorTx() {
#if ROBCO_LEGACY_V1_TX_ENABLED
  if (doorTxHead == doorTxTail) return;
  if (netState.txInFlight) return;
  if (netState.resendPending) return;
  if (netState.deferredPending) return;
  if ((millis() - doorLastAttemptMs) < DOOR_SEND_COOLDOWN_MS) return;
  doorLastAttemptMs = millis();
  rawSendDoor();
#endif
}

static void handleLampModeChanged(uint8_t) {
  emitStateIfChanged();
  robcoRequestV2Status(true);
}

bool runStartupSelfCheck() {
  bool ok = true;
  ok &= (sizeof(WireEventMsg) == 5);
  ok &= (sizeof(CommandMsg) == 8);
  ok &= (sizeof(LampsDoorsStatusMsg) == 12);
  ok &= (sanitizeMode(MODE_WARM) == MODE_WARM);
  ok &= (sanitizeMode(MODE_ALARM) == MODE_ALARM);
  ok &= (sanitizeMode(MODE_OFF) == MODE_OFF);
  ok &= (sanitizeMode((LampMode)99) == MODE_OFF);
  ok &= (DOOR_ACT_OPEN == 3);
  ok &= (DOOR_ACT_CLOSE == 4);
  ok &= (DOOR_ACT_OPENED == 5);
  ok &= (DOOR_ACT_CLOSED == 6);
  ok &= (DOOR_ACT_STOPPED == 7);
  ok &= (DDIR_NONE == 0);
  ok &= (DDIR_OPEN != DDIR_CLOSE);
  ok &= (PIN_I2C_SDA != PIN_I2C_SCL);
  ok &= (PIN_I2C_SDA != PIN_WS2812_DIN);
  ok &= (PIN_I2C_SCL != PIN_WS2812_DIN);
  ok &= (PIN_I2C_SDA != PIN_BTN_WALL);
  ok &= (PIN_I2C_SCL != PIN_BTN_WALL);
  ok &= (ROBCO_CMD_LIGHT_INTENT == 2);
  ok &= (ROBCO_CMD_DOOR_INTENT == 4);
  ok &= (ROBCO_BATTERY_PERCENT_UNKNOWN == 255U);
  ok &= (ROBCO_STATUS_FLAG_BATTERY_VALID == 0x04U);
  ok &= (ROBCO_STATUS_FLAG_LOW_BATTERY == 0x08U);
  ok &= (powerHealthName() != nullptr);
  Serial.print("[SELFTEST] result=");
  Serial.println(ok ? "PASS" : "FAIL");
  return ok;
}

static const char* const FW_VERSION =
    "v5.0.0-LD-S2.4 Samsung 35E SOC Telemetry";

static const char* const MODULE_NAME = "FALLOUT DIORAMA - WALL LAMPS AND DOOR MODULE";

void printBootBanner() {
  Serial.println();
  Serial.println("[BOOT] ══════ NEW SESSION ══════");
  Serial.println("==========================================");
  Serial.println(MODULE_NAME);
  Serial.print(" Firmware: ");
  Serial.println(FW_VERSION);
  Serial.printf(" Pins: WS2812=GP%d WallBtn=GP%d\n", PIN_WS2812_DIN, PIN_BTN_WALL);
#if POWER_MONITOR_ENABLED
  Serial.printf(" I2C: SDA=GP%d SCL=GP%d (INA219)\n", PIN_I2C_SDA, PIN_I2C_SCL);
#else
  Serial.printf(" I2C: SDA=GP%d SCL=GP%d (INA219 disabled)\n", PIN_I2C_SDA, PIN_I2C_SCL);
#endif
  Serial.println("[INFO] Short press = ON/OFF | Long press = ALARM toggle");
  Serial.println("[INFO] Door module: BTN/SW/DRV pins in door_controller.h");
#if POWER_MONITOR_ENABLED
  Serial.println("[INFO] Power monitor: INA219 telemetry + 290 mA obstacle stop/backoff");
#else
  Serial.println("[INFO] Power monitor: disabled by config");
#endif
  Serial.printf("[INFO] ROBCO v2: Intent RX + LampsDoorsStatus TX enabled | Legacy v1 TX: %s\n", ROBCO_LEGACY_V1_TX_ENABLED ? "ENABLED" : "DISABLED");
  Serial.println("==========================================");
}

// ============================================================
// STAGE 5 S2.1 REV D - WATCHDOG AND FAULT CAPTURE
// ============================================================
// The Arduino loop runs on core 1. A separate monitor task runs on core 0.
// If loop() does not begin a new iteration for 1500 ms, the monitor captures
// fault evidence, removes both motor PWM outputs and restarts the ESP32.
// The existing Task Watchdog remains a slower last-resort backstop.

static const uint32_t LOOP_WDT_TIMEOUT_MS = 2000UL;

#define SAFETY_DELAY_TEST_ENABLED 0
#define DOOR_SERIAL_TRACE_ENABLED 1
// Temporary discharge characterization output. Set to 0 after the test.
#define BATTERY_CALIBRATION_LOG_ENABLED 0

static const uint32_t SAFETY_DELAY_TEST_START_MS = 30000UL;
static const uint32_t SAFETY_DELAY_TEST_BLOCK_MS = 3000UL;
static const uint32_t LOOP_STALL_WARN_MS = 500UL;
static const uint32_t LOOP_STALL_LIMIT_MS = 1500UL;
static const uint32_t SAFETY_MONITOR_PERIOD_MS = 50UL;
static const UBaseType_t SAFETY_MONITOR_PRIORITY = 10U;
static const uint32_t TRACE_PERIOD_MS = 250UL;
static const uint32_t TRACE_SLOW_STAGE_US = 20000UL;
static const uint32_t ANOMALY_REPORT_PERIOD_MS = 1000UL;

enum LoopStage : uint8_t {
  STAGE_IDLE = 0,
  STAGE_LOOP_START = 1,
  STAGE_DOOR = 2,
  STAGE_COMMAND = 3,
  STAGE_LAMP_INPUT = 4,
  STAGE_POWER = 5,
  STAGE_OVERCURRENT = 6,
  STAGE_TX_ACK = 7,
  STAGE_TX_WATCHDOG = 8,
  STAGE_LAMP_TX = 9,
  STAGE_DOOR_TX = 10,
  STAGE_HEARTBEAT = 11,
  STAGE_V2_STATUS = 12,
  STAGE_RENDER = 13,
  STAGE_TRACE = 14,
  STAGE_SAFETY_TEST = 15
};

struct RtcDiagRecord {
  uint32_t magic;
  uint32_t uptimeMs;
  uint32_t loopCount;
  uint32_t motorStartMs;
  uint32_t stalledForMs;
  uint32_t sampleAgeMs;
  uint16_t vbusMv;
  int16_t currentMa;
  uint8_t currentStage;
  uint8_t lastCompletedStage;
  uint8_t doorState;
  uint8_t doorDir;
  uint8_t buttonRaw;
  uint8_t closedRaw;
  uint8_t openRaw;
  uint8_t duty1;
  uint8_t duty2;
  uint8_t monitorTrip;
  uint8_t reserved;
};

static const uint32_t RTC_DIAG_MAGIC = 0x52444734UL;  // "RDG4"
static RTC_NOINIT_ATTR RtcDiagRecord gRtcDiag;

static volatile uint32_t gLoopHeartbeatMs = 0U;
static volatile bool gSafetyMonitorArmed = false;
static bool gLoopWatchdogArmed = false;
static esp_reset_reason_t gBootResetReason = ESP_RST_UNKNOWN;
static bool gPrevMonitorTrip = false;
static bool gSafetyDelayTestDone = false;
static bool gDiagWasMoving = false;
static uint32_t gTraceLastMs = 0U;
static uint32_t gAnomalyLastMs = 0U;
static bool gTraceStateInit = false;
static uint8_t gTraceLastState = 0U;
static uint8_t gTraceLastDir = 0U;

static const char* loopStageName(uint8_t stage) {
  switch (stage) {
    case STAGE_LOOP_START: return "LOOP_START";
    case STAGE_DOOR: return "DOOR";
    case STAGE_COMMAND: return "COMMAND";
    case STAGE_LAMP_INPUT: return "LAMP_INPUT";
    case STAGE_POWER: return "POWER_I2C";
    case STAGE_OVERCURRENT: return "OVERCURRENT";
    case STAGE_TX_ACK: return "TX_ACK";
    case STAGE_TX_WATCHDOG: return "TX_WATCHDOG";
    case STAGE_LAMP_TX: return "LAMP_TX";
    case STAGE_DOOR_TX: return "DOOR_TX";
    case STAGE_HEARTBEAT: return "HEARTBEAT";
    case STAGE_V2_STATUS: return "V2_STATUS";
    case STAGE_RENDER: return "RENDER";
    case STAGE_TRACE: return "TRACE_SERIAL";
    case STAGE_SAFETY_TEST: return "SAFETY_TEST";
    default: return "IDLE";
  }
}

static inline void diagStageBegin(uint8_t stage) {
  gRtcDiag.currentStage = stage;
}

static inline void diagStageComplete(uint8_t stage) {
  gRtcDiag.lastCompletedStage = stage;
}

static bool diagDoorMoving() {
  return _door::state == DOOR_MOVING_OPEN ||
         _door::state == DOOR_MOVING_CLOSE;
}

static inline void diagCaptureMovementStart() {
  const bool moving = diagDoorMoving();
  if (moving && !gDiagWasMoving) {
    gRtcDiag.motorStartMs = millis();
  }
  gDiagWasMoving = moving;
}

static void loopWatchdogBegin() {
  esp_task_wdt_config_t cfg{};
  cfg.timeout_ms = LOOP_WDT_TIMEOUT_MS;
  cfg.idle_core_mask = 0U;
  cfg.trigger_panic = true;

  esp_err_t err = esp_task_wdt_init(&cfg);
  if (err == ESP_ERR_INVALID_STATE) {
    err = esp_task_wdt_reconfigure(&cfg);
  }

  if (err == ESP_OK) {
    const esp_err_t taskStatus = esp_task_wdt_status(NULL);
    if (taskStatus == ESP_ERR_NOT_FOUND) {
      err = esp_task_wdt_add(NULL);
    } else if (taskStatus == ESP_OK) {
      err = ESP_OK;
    } else {
      err = taskStatus;
    }
  }

  gLoopWatchdogArmed = (err == ESP_OK);

  Serial.printf(
    "[WDT] Loop watchdog %s | requested=%lu ms | err=%d\n",
    gLoopWatchdogArmed ? "ARMED" : "FAILED",
    (unsigned long)LOOP_WDT_TIMEOUT_MS,
    (int)err
  );
}

// Core-0 monitor. Read heartbeat before millis() to prevent an unsigned-wrap
// false trip if core 1 updates the heartbeat between the two operations.
static void safetyMonitorTask(void*) {
  bool warned = false;

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(SAFETY_MONITOR_PERIOD_MS));
    if (!gSafetyMonitorArmed) continue;

    const uint32_t heartbeat = gLoopHeartbeatMs;
    const uint32_t now = millis();
    const int32_t stalled = (int32_t)(now - heartbeat);

    if (stalled < (int32_t)LOOP_STALL_WARN_MS) {
      warned = false;
      continue;
    }

    if (!warned) {
      warned = true;
      esp_rom_printf(
        "[SAFETY] WARN loop stalled %d ms | current=%u completed=%u\n",
        (int)stalled,
        (unsigned)gRtcDiag.currentStage,
        (unsigned)gRtcDiag.lastCompletedStage
      );
    }

    if (stalled < (int32_t)LOOP_STALL_LIMIT_MS) continue;

    // Capture the evidence while motor outputs still show the pre-cut duty.
    const _power::PowerStatus& p = powerGetStatus();
    gRtcDiag.uptimeMs = now;
    gRtcDiag.stalledForMs = (uint32_t)stalled;
    gRtcDiag.doorState = (uint8_t)_door::state;
    gRtcDiag.doorDir = (uint8_t)_door::lastDir;
    gRtcDiag.buttonRaw = (uint8_t)digitalRead(PIN_DOOR_BTN);
    gRtcDiag.closedRaw = (uint8_t)digitalRead(PIN_DOOR_SW1);
    gRtcDiag.openRaw = (uint8_t)digitalRead(PIN_DOOR_SW2);
    gRtcDiag.duty1 = (uint8_t)constrain((int)ledcRead(PIN_DOOR_IN1), 0, 255);
    gRtcDiag.duty2 = (uint8_t)constrain((int)ledcRead(PIN_DOOR_IN2), 0, 255);
    gRtcDiag.vbusMv = robcoVoltageToMv(p.busVoltage_V);
    gRtcDiag.currentMa = robcoCurrentToMa(p.current_mA);
    gRtcDiag.sampleAgeMs = now - p.lastSampleMs;
    gRtcDiag.monitorTrip = 1U;

    // Safety action must precede logging and restart.
    ledcWrite(PIN_DOOR_IN1, 0);
    ledcWrite(PIN_DOOR_IN2, 0);

    esp_rom_printf(
      "[SAFETY] TRIP motor cut | stalled=%d ms | current=%u completed=%u\n",
      (int)stalled,
      (unsigned)gRtcDiag.currentStage,
      (unsigned)gRtcDiag.lastCompletedStage
    );

    esp_restart();
  }
}

static void safetyMonitorBegin() {
  gLoopHeartbeatMs = millis();

  const BaseType_t rc = xTaskCreatePinnedToCore(
    safetyMonitorTask,
    "door_safety",
    3072,
    nullptr,
    SAFETY_MONITOR_PRIORITY,
    nullptr,
    0
  );

  gSafetyMonitorArmed = (rc == pdPASS);

  Serial.printf(
    "[SAFETY] Monitor %s | core=0 | warn=%lu ms | limit=%lu ms\n",
    gSafetyMonitorArmed ? "ARMED" : "FAILED",
    (unsigned long)LOOP_STALL_WARN_MS,
    (unsigned long)LOOP_STALL_LIMIT_MS
  );
}

static void diagBootReport() {
  const bool valid = (gRtcDiag.magic == RTC_DIAG_MAGIC);

  if (valid && gBootResetReason != ESP_RST_POWERON) {
    gPrevMonitorTrip = (gRtcDiag.monitorTrip != 0U);

    const long sinceMotorStart =
      (gRtcDiag.motorStartMs != 0U)
        ? (long)(gRtcDiag.uptimeMs - gRtcDiag.motorStartMs)
        : -1L;

    Serial.printf(
      "[DIAG] Previous | reset=%d monitor=%u | current=%s(%u) "
      "completed=%s(%u) | stalled=%lu ms | uptime=%lu ms | loops=%lu\n",
      (int)gBootResetReason,
      (unsigned)gRtcDiag.monitorTrip,
      loopStageName(gRtcDiag.currentStage),
      (unsigned)gRtcDiag.currentStage,
      loopStageName(gRtcDiag.lastCompletedStage),
      (unsigned)gRtcDiag.lastCompletedStage,
      (unsigned long)gRtcDiag.stalledForMs,
      (unsigned long)gRtcDiag.uptimeMs,
      (unsigned long)gRtcDiag.loopCount
    );

    Serial.printf(
      "[DIAG] Door:%s Dir:%s | sinceMotor=%ld ms | BTN=%u CL=%u OP=%u | "
      "D1=%u D2=%u | V=%u mV I=%d mA age=%lu ms\n",
      doorStateName((DoorState)gRtcDiag.doorState),
      doorDirName((DoorDirection)gRtcDiag.doorDir),
      sinceMotorStart,
      (unsigned)gRtcDiag.buttonRaw,
      (unsigned)gRtcDiag.closedRaw,
      (unsigned)gRtcDiag.openRaw,
      (unsigned)gRtcDiag.duty1,
      (unsigned)gRtcDiag.duty2,
      (unsigned)gRtcDiag.vbusMv,
      (int)gRtcDiag.currentMa,
      (unsigned long)gRtcDiag.sampleAgeMs
    );
  } else {
    Serial.printf(
      "[DIAG] Previous run record unavailable | reset=%d\n",
      (int)gBootResetReason
    );
  }

  memset(&gRtcDiag, 0, sizeof(gRtcDiag));
  gRtcDiag.magic = RTC_DIAG_MAGIC;
}

static void diagTraceTransition() {
#if DOOR_SERIAL_TRACE_ENABLED
  const uint8_t state = (uint8_t)_door::state;
  const uint8_t dir = (uint8_t)_door::lastDir;

  if (gTraceStateInit &&
      state == gTraceLastState &&
      dir == gTraceLastDir) {
    return;
  }

  gTraceStateInit = true;
  gTraceLastState = state;
  gTraceLastDir = dir;

  diagStageBegin(STAGE_TRACE);
  Serial.printf(
    "[TRACE] Transition | t=%lu | State:%s | Dir:%s\n",
    (unsigned long)millis(),
    doorStateName(_door::state),
    doorDirName(_door::lastDir)
  );
  diagStageComplete(STAGE_TRACE);
#endif
}

static void diagSlowStage(uint8_t stage, uint32_t elapsedUs) {
#if DOOR_SERIAL_TRACE_ENABLED
  if (elapsedUs < TRACE_SLOW_STAGE_US) return;

  diagStageBegin(STAGE_TRACE);
  Serial.printf(
    "[TRACE] SLOW STAGE | t=%lu | %s | %lu us | Door:%s\n",
    (unsigned long)millis(),
    loopStageName(stage),
    (unsigned long)elapsedUs,
    doorStateName(_door::state)
  );
  diagStageComplete(STAGE_TRACE);
#else
  (void)stage;
  (void)elapsedUs;
#endif
}

static void diagCheckDutyAnomaly() {
#if DOOR_SERIAL_TRACE_ENABLED
  const DoorState state = _door::state;
  if (robcoDoorBackoffActive() ||
      state == DOOR_MOVING_OPEN ||
      state == DOOR_MOVING_CLOSE ||
      state == DOOR_STOPPING) {
    return;
  }


  const uint32_t duty1 = ledcRead(PIN_DOOR_IN1);
  const uint32_t duty2 = ledcRead(PIN_DOOR_IN2);
  if (duty1 == 0U && duty2 == 0U) return;

  const uint32_t now = millis();
  if ((uint32_t)(now - gAnomalyLastMs) < ANOMALY_REPORT_PERIOD_MS) return;
  gAnomalyLastMs = now;

  diagStageBegin(STAGE_TRACE);
  Serial.printf(
    "[TRACE] ANOMALY duty nonzero | t=%lu | State:%s | D1=%lu D2=%lu\n",
    (unsigned long)now,
    doorStateName(state),
    (unsigned long)duty1,
    (unsigned long)duty2
  );
  diagStageComplete(STAGE_TRACE);
#endif
}

// ------------------------------------------------------------
// Temporary battery discharge logger (CSV over Serial).
// One line per 60 s. Integrates consumed mAh from every new
// INA219 sample. INA219 sits on the battery line before the
// boost converters, so these values describe the battery.
// ------------------------------------------------------------
#if BATTERY_CALIBRATION_LOG_ENABLED
static const uint32_t BATLOG_PERIOD_MS = 60000UL;
static bool gBatLogStarted = false;
static uint32_t gBatLogStartMs = 0U;
static uint32_t gBatLogLastPrintMs = 0U;
static uint32_t gBatLogLastSampleMs = 0U;
static double gBatLogConsumedMah = 0.0;

static void batteryCalibrationLogService() {
  const _power::PowerStatus& p = powerGetStatus();
  if (!p.sensorReady || !p.sampleValid) return;

  const uint32_t now = millis();

  if (!gBatLogStarted) {
    gBatLogStarted = true;
    gBatLogStartMs = now;
    gBatLogLastPrintMs = now - BATLOG_PERIOD_MS;  // first line immediately
    gBatLogLastSampleMs = p.lastSampleMs;
    Serial.println("BATLOG,elapsed_s,voltage_mV,current_mA,consumed_mAh,lamp,door");
  }

  // Integrate each new sample exactly once.
  if (p.lastSampleMs != gBatLogLastSampleMs) {
    const uint32_t dtMs = p.lastSampleMs - gBatLogLastSampleMs;
    gBatLogLastSampleMs = p.lastSampleMs;
    const float currentMa = p.current_mA;
    if (isfinite(currentMa) && currentMa > 0.0f && dtMs < 5000UL) {
      gBatLogConsumedMah += (double)currentMa * (double)dtMs / 3600000.0;
    }
  }

  if ((uint32_t)(now - gBatLogLastPrintMs) < BATLOG_PERIOD_MS) return;
  gBatLogLastPrintMs = now;

  Serial.printf(
    "BATLOG,%lu,%u,%d,%.3f,%s,%s\n",
    (unsigned long)((now - gBatLogStartMs) / 1000UL),
    (unsigned)robcoVoltageToMv(p.busVoltage_V),
    (int)robcoCurrentToMa(p.current_mA),
    gBatLogConsumedMah,
    robcoLampModeName(robcoLampModeFromLocal()),
    doorStateName(_door::state)
  );
}
#endif


static void showResetReasonOnLed() {
  const esp_reset_reason_t reason = gBootResetReason;
  CRGB color = CRGB::Black;

  if (gPrevMonitorTrip) {
    color = CRGB::Cyan;
  } else {
    switch (reason) {
      case ESP_RST_TASK_WDT:
      case ESP_RST_INT_WDT:
      case ESP_RST_WDT:      color = CRGB::Red;    break;
      case ESP_RST_BROWNOUT: color = CRGB::Yellow; break;
      case ESP_RST_PANIC:    color = CRGB::Purple; break;
      default: break;
    }
  }

  Serial.printf("[BOOT] Reset reason: %d\n", (int)reason);
  if (color == CRGB::Black) return;

  for (uint8_t i = 0; i < 5; ++i) {
    FastLED.showColor(color);
    delay(200);
    FastLED.showColor(CRGB::Black);
    delay(200);
  }
}

void setup() {
  // Safety: force both bridge inputs LOW before any other initialization.
  pinMode(PIN_DOOR_IN1, OUTPUT);
  digitalWrite(PIN_DOOR_IN1, LOW);
  pinMode(PIN_DOOR_IN2, OUTPUT);
  digitalWrite(PIN_DOOR_IN2, LOW);

  gBootResetReason = esp_reset_reason();

  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 250U) yield();
  delay(1000);

  printBootBanner();
  diagBootReport();

  gSelfTestOk = runStartupSelfCheck();
  if (!gSelfTestOk) {
    pinMode(PIN_WS2812_DIN, OUTPUT);
    digitalWrite(PIN_WS2812_DIN, LOW);
    return;
  }

  netState.espNowReady = initEspNow();
  doorSetup();
  robcoSyncDoorWireStateFromController();
  _door::onDoorEvent = queueDoorEvent;

  FastLED.addLeds<LED_TYPE, PIN_WS2812_DIN, COLOR_ORDER>(leds, NUM_LEDS);
  FastLED.setBrightness(_lamp::MAX_BRIGHTNESS);
  FastLED.setMaxRefreshRate(100);
  FastLED.clear(true);

  showResetReasonOnLed();

  lampSetup();
  lampForceMode(MODE_OFF);
  _lamp::onLampModeChanged = handleLampModeChanged;
  powerSetup();

  robcoRequestV2Status(true);
  robcoPumpV2Status();

  Serial.printf("[INFO] Init complete. FW: %s\n", FW_VERSION);

  loopWatchdogBegin();
  safetyMonitorBegin();
}

void loop() {
  if (!gSelfTestOk) return;

  gLoopHeartbeatMs = millis();
  diagStageBegin(STAGE_LOOP_START);

  gRtcDiag.uptimeMs = gLoopHeartbeatMs;
  gRtcDiag.loopCount++;
  gRtcDiag.doorState = (uint8_t)_door::state;
  gRtcDiag.doorDir = (uint8_t)_door::lastDir;

  const _power::PowerStatus& cachedPower = powerGetStatus();
  gRtcDiag.vbusMv = robcoVoltageToMv(cachedPower.busVoltage_V);
  gRtcDiag.currentMa = robcoCurrentToMa(cachedPower.current_mA);
  gRtcDiag.sampleAgeMs = gLoopHeartbeatMs - cachedPower.lastSampleMs;

  if (gLoopWatchdogArmed) {
    esp_task_wdt_reset();
  }

#if SAFETY_DELAY_TEST_ENABLED
  if (!gSafetyDelayTestDone &&
      gSafetyMonitorArmed &&
      !gPrevMonitorTrip &&
      gBootResetReason != ESP_RST_TASK_WDT &&
      gBootResetReason != ESP_RST_INT_WDT &&
      millis() >= SAFETY_DELAY_TEST_START_MS) {
    gSafetyDelayTestDone = true;
    diagStageBegin(STAGE_SAFETY_TEST);

    Serial.printf(
      "[SAFETY TEST] BEGIN | t=%lu | blocking loop for %lu ms\n",
      (unsigned long)millis(),
      (unsigned long)SAFETY_DELAY_TEST_BLOCK_MS
    );
    Serial.flush();

    delay(SAFETY_DELAY_TEST_BLOCK_MS);

    Serial.println("[SAFETY TEST] FAIL | monitor did not restart the chip");
  }
#endif

  uint32_t t0;
  uint32_t dtDoor;
  uint32_t dtCmd;
  uint32_t dtLamp;
  uint32_t dtPower;
  uint32_t dtOvc;
  uint32_t dtTxAck;
  uint32_t dtTxWdt;
  uint32_t dtLampTx;
  uint32_t dtDoorTx;
  uint32_t dtHeartbeat;
  uint32_t dtV2;

  diagStageBegin(STAGE_DOOR);
  t0 = micros();
  if (!robcoDoorBackoffActive()) {
    doorLoop();
  }
  dtDoor = micros() - t0;
  diagStageComplete(STAGE_DOOR);
  diagCaptureMovementStart();
  diagSlowStage(STAGE_DOOR, dtDoor);

  diagStageBegin(STAGE_COMMAND);
  t0 = micros();
  robcoPumpV2CommandRx();
  dtCmd = micros() - t0;
  diagStageComplete(STAGE_COMMAND);
  diagCaptureMovementStart();
  diagSlowStage(STAGE_COMMAND, dtCmd);

  diagStageBegin(STAGE_LAMP_INPUT);
  t0 = micros();
  lampLoopInput();
  dtLamp = micros() - t0;
  diagStageComplete(STAGE_LAMP_INPUT);
  diagSlowStage(STAGE_LAMP_INPUT, dtLamp);

  diagStageBegin(STAGE_POWER);
  t0 = micros();
  powerLoop();
  dtPower = micros() - t0;
  diagStageComplete(STAGE_POWER);
  diagSlowStage(STAGE_POWER, dtPower);

#if BATTERY_CALIBRATION_LOG_ENABLED
  batteryCalibrationLogService();
#endif

  diagStageBegin(STAGE_OVERCURRENT);
  t0 = micros();
  robcoPumpDoorOvercurrentProtection();
  dtOvc = micros() - t0;
  diagStageComplete(STAGE_OVERCURRENT);
  diagCaptureMovementStart();
  diagSlowStage(STAGE_OVERCURRENT, dtOvc);

  diagStageBegin(STAGE_TX_ACK);
  t0 = micros();
  pumpTxState();
  dtTxAck = micros() - t0;
  diagStageComplete(STAGE_TX_ACK);
  diagSlowStage(STAGE_TX_ACK, dtTxAck);

  diagStageBegin(STAGE_TX_WATCHDOG);
  t0 = micros();
  pumpTxWatchdog();
  dtTxWdt = micros() - t0;
  diagStageComplete(STAGE_TX_WATCHDOG);
  diagSlowStage(STAGE_TX_WATCHDOG, dtTxWdt);

  diagStageBegin(STAGE_LAMP_TX);
  t0 = micros();
  pumpLampTxState();
  dtLampTx = micros() - t0;
  diagStageComplete(STAGE_LAMP_TX);
  diagSlowStage(STAGE_LAMP_TX, dtLampTx);

  diagStageBegin(STAGE_DOOR_TX);
  t0 = micros();
  pumpDoorTx();
  dtDoorTx = micros() - t0;
  diagStageComplete(STAGE_DOOR_TX);
  diagSlowStage(STAGE_DOOR_TX, dtDoorTx);

  diagStageBegin(STAGE_HEARTBEAT);
  t0 = micros();
  pumpHeartbeat();
  dtHeartbeat = micros() - t0;
  diagStageComplete(STAGE_HEARTBEAT);
  diagSlowStage(STAGE_HEARTBEAT, dtHeartbeat);

  diagStageBegin(STAGE_V2_STATUS);
  t0 = micros();
  robcoPumpV2Status();
  dtV2 = micros() - t0;
  diagStageComplete(STAGE_V2_STATUS);
  diagSlowStage(STAGE_V2_STATUS, dtV2);

  diagStageBegin(STAGE_TRACE);
  diagTraceTransition();
  diagCheckDutyAnomaly();

#if DOOR_SERIAL_TRACE_ENABLED
  const bool traceThis =
    (diagDoorMoving() || robcoDoorBackoffActive()) &&
    (uint32_t)(millis() - gTraceLastMs) >= TRACE_PERIOD_MS;

  if (traceThis) {
    gTraceLastMs = millis();
    const _power::PowerStatus& p = powerGetStatus();

    Serial.printf(
      "[TRACE] t=%lu | %s %s | BTN=%d CL=%d OP=%d | D1=%lu D2=%lu | "
      "V=%.3f I=%.1f age=%lu | us door=%lu cmd=%lu lamp=%lu pwr=%lu "
      "ovc=%lu ack=%lu txwdt=%lu ltx=%lu dtx=%lu hb=%lu v2=%lu\n",
      (unsigned long)millis(),
      doorStateName(_door::state),
      doorDirName(_door::lastDir),
      digitalRead(PIN_DOOR_BTN),
      digitalRead(PIN_DOOR_SW1),
      digitalRead(PIN_DOOR_SW2),
      (unsigned long)ledcRead(PIN_DOOR_IN1),
      (unsigned long)ledcRead(PIN_DOOR_IN2),
      p.busVoltage_V,
      p.current_mA,
      (unsigned long)(millis() - p.lastSampleMs),
      (unsigned long)dtDoor,
      (unsigned long)dtCmd,
      (unsigned long)dtLamp,
      (unsigned long)dtPower,
      (unsigned long)dtOvc,
      (unsigned long)dtTxAck,
      (unsigned long)dtTxWdt,
      (unsigned long)dtLampTx,
      (unsigned long)dtDoorTx,
      (unsigned long)dtHeartbeat,
      (unsigned long)dtV2
    );
  }
#endif

  diagStageComplete(STAGE_TRACE);

  static uint32_t lastFrame = 0U;
  const uint32_t now = millis();
  if ((uint32_t)(now - lastFrame) < 16U) {
    diagStageBegin(STAGE_IDLE);
    return;
  }
  lastFrame = now;

  diagStageBegin(STAGE_RENDER);
  lampRenderFrame();
  diagStageComplete(STAGE_RENDER);
  diagStageBegin(STAGE_IDLE);
}
