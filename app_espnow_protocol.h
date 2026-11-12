#ifndef APP_ESPNOW_PROTOCOL_H
#define APP_ESPNOW_PROTOCOL_H

/*
  ROBCO shared ESP-NOW wire contract
  Version: v0.3.2-dual-plane-freeze1

  Permanent architecture:
  - V2 is the state and control plane between Terminal and modules.
  - V1 is the event plane from modules to Audio Server for SFX.
  - V1 is intentionally retained; it is not a temporary migration bridge.

  Ownership:
  - This file owns constants, packed packet layouts and label helpers only.
  - This file must not own ESP-NOW runtime, queues, callbacks, app state or UI.
*/

#include <Arduino.h>
#include <stdint.h>

#define ROBCO_PROTO_VERSION_LEGACY 0x01U
#define ROBCO_PROTO_VERSION_V2     0x02U

#define ROBCO_BATTERY_PERCENT_UNKNOWN 255U
#define ROBCO_TRACK_INDEX_NONE        0U

#define ROBCO_SRC_NONE          0U
#define ROBCO_SRC_TRIPOD        1U
#define ROBCO_SRC_WALLLAMP      2U
#define ROBCO_SRC_DOOR          3U
#define ROBCO_SRC_ALARM         4U
#define ROBCO_SRC_AUDIO_SERVER  5U
#define ROBCO_SRC_TERMINAL      6U
#define ROBCO_SRC_LAMPS_DOORS   7U

#define ROBCO_MSG_RADIO_STATUS        0x10U
#define ROBCO_MSG_LAMPS_DOORS_STATUS  0x11U
#define ROBCO_MSG_COMMAND             0x20U

#define ROBCO_LAMP_MODE_WARM     0U
#define ROBCO_LAMP_MODE_ALARM    1U
#define ROBCO_LAMP_MODE_OFF      2U
#define ROBCO_LAMP_MODE_UNKNOWN  255U

#define ROBCO_DOOR_STATE_UNKNOWN  0U
#define ROBCO_DOOR_STATE_CLOSED   1U
#define ROBCO_DOOR_STATE_OPENING  2U
#define ROBCO_DOOR_STATE_OPEN     3U
#define ROBCO_DOOR_STATE_CLOSING  4U
#define ROBCO_DOOR_STATE_STOPPED  5U
#define ROBCO_DOOR_STATE_ERROR    6U

#define ROBCO_RADIO_STATE_UNKNOWN    0U
#define ROBCO_RADIO_STATE_STOPPED    1U
#define ROBCO_RADIO_STATE_PLAYING    2U
#define ROBCO_RADIO_STATE_ERROR      3U
#define ROBCO_RADIO_STATE_NO_SIGNAL  4U

#define ROBCO_STATUS_FLAG_VALID           0x01U
#define ROBCO_STATUS_FLAG_INA219_VALID    0x02U
#define ROBCO_STATUS_FLAG_BATTERY_VALID   0x04U
#define ROBCO_STATUS_FLAG_LOW_BATTERY     0x08U
#define ROBCO_STATUS_FLAG_OVERCURRENT     0x10U
#define ROBCO_STATUS_FLAG_EXTERNAL_POWER  0x20U

#define ROBCO_RADIO_STATE_MASK           0x07U
#define ROBCO_RADIO_FLAG_PLAYING         0x08U
#define ROBCO_RADIO_FLAG_SFX_ACTIVE      0x10U
#define ROBCO_RADIO_FLAG_TRIPOD_KNOWN    0x20U
#define ROBCO_RADIO_FLAG_TRIPOD_ON       0x40U

#define ROBCO_SFX_SLOT_TRIPOD     0U
#define ROBCO_SFX_SLOT_WALL_LAMP  1U
#define ROBCO_SFX_SLOT_DOOR       2U
#define ROBCO_SFX_SLOT_ALARM      3U
#define ROBCO_SFX_SLOT_COUNT      4U

#define ROBCO_TARGET_LIGHTS        1U
#define ROBCO_TARGET_DOOR          2U
#define ROBCO_TARGET_RADIO         3U
#define ROBCO_TARGET_AUDIO_SERVER  4U
#define ROBCO_TARGET_LAMPS_DOORS   5U

#define ROBCO_CMD_NONE                0U
#define ROBCO_CMD_SET_LAMP_MODE       1U
#define ROBCO_CMD_LIGHT_INTENT        2U
#define ROBCO_LIGHT_INTENT_MAIN_PRESS   1U
#define ROBCO_LIGHT_INTENT_ALARM_PRESS  2U

#define ROBCO_CMD_DOOR_OPEN           1U
#define ROBCO_CMD_DOOR_CLOSE          2U
#define ROBCO_CMD_DOOR_STOP           3U
#define ROBCO_CMD_DOOR_INTENT         4U
#define ROBCO_DOOR_INTENT_BUTTON_PRESS 1U

#define ROBCO_CMD_RADIO_PREV          1U
#define ROBCO_CMD_RADIO_PLAY          2U
#define ROBCO_CMD_RADIO_STOP          3U
#define ROBCO_CMD_RADIO_NEXT          4U
#define ROBCO_CMD_RADIO_SET_VOLUME    5U
#define ROBCO_CMD_RADIO_SET_SFX_VOL   6U
#define ROBCO_CMD_GET_STATUS          250U

struct __attribute__((packed)) WireEventMsg {
  uint8_t version;
  uint8_t source;
  uint8_t action;
  uint8_t payload;
  uint8_t seq;
};

struct __attribute__((packed)) LampsDoorsStatusMsg {
  uint8_t  version;
  uint8_t  source;
  uint8_t  msgType;
  uint8_t  lampMode;
  uint8_t  doorState;
  uint8_t  flags;
  uint8_t  batteryPercent;
  uint16_t busVoltageMv;
  int16_t  currentMa;
  uint8_t  seq;
};

struct __attribute__((packed)) RadioStatusMsg {
  uint8_t  version;
  uint8_t  source;
  uint8_t  msgType;
  uint8_t  stateFlags;
  uint8_t  radioVolume;
  uint8_t  trackIndex;
  uint8_t  sfxVolume[ROBCO_SFX_SLOT_COUNT];
  uint8_t  flags;
  uint8_t  batteryPercent;
  uint16_t busVoltageMv;
  int16_t  currentMa;
  uint8_t  seq;
};

struct __attribute__((packed)) CommandMsg {
  uint8_t version;
  uint8_t source;
  uint8_t msgType;
  uint8_t target;
  uint8_t commandId;
  uint8_t arg0;
  uint8_t arg1;
  uint8_t seq;
};

static_assert(sizeof(WireEventMsg) == 5, "WireEventMsg must be 5 bytes");
static_assert(sizeof(CommandMsg) == 8, "CommandMsg must be 8 bytes");
static_assert(sizeof(LampsDoorsStatusMsg) == 12, "LampsDoorsStatusMsg must be 12 bytes");
static_assert(sizeof(RadioStatusMsg) == 17, "RadioStatusMsg must be 17 bytes");

static inline bool robco_status_flag_is_set(uint8_t flags, uint8_t flag) {
  return (flags & flag) != 0U;
}

static inline uint8_t robco_clamp_percent(uint8_t value) {
  return value > 100U ? 100U : value;
}

static inline bool robco_battery_percent_is_known(uint8_t percent, uint8_t flags) {
  return robco_status_flag_is_set(flags, ROBCO_STATUS_FLAG_BATTERY_VALID) &&
         percent <= 100U;
}

static inline const char* robco_source_label(uint8_t source) {
  switch (source) {
    case ROBCO_SRC_TRIPOD: return "TRIPOD";
    case ROBCO_SRC_WALLLAMP: return "WALL LAMP";
    case ROBCO_SRC_DOOR: return "DOOR";
    case ROBCO_SRC_ALARM: return "ALARM";
    case ROBCO_SRC_AUDIO_SERVER: return "AUDIO SERVER";
    case ROBCO_SRC_TERMINAL: return "TERMINAL";
    case ROBCO_SRC_LAMPS_DOORS: return "LAMPS DOORS";
    default: return "UNKNOWN";
  }
}

static inline const char* robco_target_label(uint8_t target) {
  switch (target) {
    case ROBCO_TARGET_LIGHTS: return "LIGHTS";
    case ROBCO_TARGET_DOOR: return "DOOR";
    case ROBCO_TARGET_RADIO: return "RADIO";
    case ROBCO_TARGET_AUDIO_SERVER: return "AUDIO SERVER";
    case ROBCO_TARGET_LAMPS_DOORS: return "LAMPS DOORS";
    default: return "UNKNOWN";
  }
}

static inline const char* robco_command_label(uint8_t target, uint8_t commandId) {
  if (target == ROBCO_TARGET_LIGHTS) {
    if (commandId == ROBCO_CMD_SET_LAMP_MODE) return "SET LAMP MODE";
    if (commandId == ROBCO_CMD_LIGHT_INTENT) return "LIGHT INTENT";
  }
  if (target == ROBCO_TARGET_DOOR) {
    if (commandId == ROBCO_CMD_DOOR_OPEN) return "DOOR OPEN";
    if (commandId == ROBCO_CMD_DOOR_CLOSE) return "DOOR CLOSE";
    if (commandId == ROBCO_CMD_DOOR_STOP) return "DOOR STOP";
    if (commandId == ROBCO_CMD_DOOR_INTENT) return "DOOR INTENT";
  }
  if (target == ROBCO_TARGET_RADIO || target == ROBCO_TARGET_AUDIO_SERVER) {
    if (commandId == ROBCO_CMD_RADIO_PREV) return "RADIO PREV";
    if (commandId == ROBCO_CMD_RADIO_PLAY) return "RADIO PLAY";
    if (commandId == ROBCO_CMD_RADIO_STOP) return "RADIO STOP";
    if (commandId == ROBCO_CMD_RADIO_NEXT) return "RADIO NEXT";
    if (commandId == ROBCO_CMD_RADIO_SET_VOLUME) return "RADIO SET VOLUME";
    if (commandId == ROBCO_CMD_RADIO_SET_SFX_VOL) return "RADIO SET SFX VOLUME";
  }
  if (commandId == ROBCO_CMD_GET_STATUS) return "GET STATUS";
  return "UNKNOWN";
}

#endif // APP_ESPNOW_PROTOCOL_H
