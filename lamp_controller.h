// ============================================================
// LAMP CONTROLLER MODULE
// lamp_controller.h - stage 1 extraction-ready variant
//
// Scope of this module:
// - Wall button input handling
// - Lamp mode state machine
// - Warm/Alarm/OFF animation state
// - LED frame rendering
//
// Out of scope for this module:
// - ESP-NOW transport
// - TX retry / heartbeat / ACK handling
// - Wire protocol packing
//
// REVISION HISTORY:
// v1.0.0
// - Lamp controller module extracted from the monolithic firmware.
// - Wall button handling moved into a dedicated module.
// - Warm, Alarm and OFF rendering logic grouped behind a stable API.
//
// v1.0.1
// - Stage 1 extraction bridge added for safe refactor.
// - Lamp mode change callback introduced for the main firmware.
// - Transport ownership intentionally kept in the main .ino file.
//
// v1.0.2
// - Startup callback side effect reduced in the main firmware setup order.
// - Module prepared for traceable Stage 1 validation after include-order fix.
// - Revision history extended for offline Arduino IDE maintenance.
// ============================================================
#pragma once
#include <Arduino.h>
#include <FastLED.h>
#include "project_config.h"

#ifndef PIN_BTN_WALL
#error "PIN_BTN_WALL must be defined before including lamp_controller.h"
#endif
#ifndef NUM_LEDS
#error "NUM_LEDS must be defined before including lamp_controller.h"
#endif

extern CRGB leds[];

enum LampMode : uint8_t { MODE_WARM = 0, MODE_ALARM = 1, MODE_OFF = 2 };
static_assert((uint8_t)MODE_WARM == 0, "MODE_WARM drift");
static_assert((uint8_t)MODE_ALARM == 1, "MODE_ALARM drift");
static_assert((uint8_t)MODE_OFF == 2, "MODE_OFF drift");

namespace _lamp {
  typedef void (*LampModeChangedCallback)(uint8_t mode);

  SmartButton wallBtn(PIN_BTN_WALL);
  LampMode currentMode = MODE_OFF;
  LampMode preAlarmMode = MODE_OFF;

  static const uint8_t MAX_BRIGHTNESS = 180;
  static const uint8_t WARM_R = 255;
  static const uint8_t WARM_G = 85;
  static const uint8_t WARM_B = 10;
  static const uint8_t FLICKER_CHANCE_RUN = 2;
  static const uint32_t MODE_BLACKOUT_MS = 25;

  uint32_t modeBlackoutUntilMs = 0;
  bool warmReset = true;
  uint32_t warmStartMs = 0;
  uint8_t warmBootEventsLeft = 0;
  uint32_t warmNextBootEventMs = 0;
  uint32_t warmBootEventEndMs = 0;
  uint32_t warmRunFlickerUntilMs = 0;
  uint8_t warmRunFlickerDepth = 0;
  bool alarmReset = true;

  LampModeChangedCallback onLampModeChanged = nullptr;
}

inline LampMode sanitizeMode(LampMode m) {
  switch (m) {
    case MODE_WARM:
    case MODE_ALARM:
    case MODE_OFF:
      return m;
    default:
      return MODE_OFF;
  }
}

inline LampMode lampGetMode() {
  return _lamp::currentMode;
}

inline LampMode lampGetPreAlarmMode() {
  return _lamp::preAlarmMode;
}

inline bool lampInBlackout(uint32_t now) {
  return (int32_t)(now - _lamp::modeBlackoutUntilMs) < 0;
}

inline void lampSetModeInternal(LampMode m, bool notify) {
  using namespace _lamp;
  currentMode = sanitizeMode(m);
  if (currentMode == MODE_WARM) warmReset = true;
  if (currentMode == MODE_ALARM) alarmReset = true;
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  FastLED.show();
  modeBlackoutUntilMs = millis() + MODE_BLACKOUT_MS;

#if LOG_LAMP_EVENTS
  Serial.print("[MODE] -> ");
  switch (currentMode) {
    case MODE_WARM: Serial.println("WARM"); break;
    case MODE_ALARM: Serial.println("ALARM"); break;
    case MODE_OFF: Serial.println("OFF"); break;
    default: Serial.println("OFF"); break;
  }
#endif

  if (notify && onLampModeChanged) onLampModeChanged((uint8_t)currentMode);
}

inline void lampForceMode(LampMode m) {
  lampSetModeInternal(m, true);
}

inline void lampSetup() {
  using namespace _lamp;
  wallBtn.begin();
  warmReset = true;
  alarmReset = true;
  preAlarmMode = MODE_OFF;
  currentMode = MODE_OFF;
  modeBlackoutUntilMs = 0;
}

inline void lampLoopInput() {
  using namespace _lamp;
  currentMode = sanitizeMode(currentMode);
  preAlarmMode = (preAlarmMode == MODE_WARM) ? MODE_WARM : MODE_OFF;

  wallBtn.update();
  if (wallBtn.wasShortPressed()) {
    if (currentMode == MODE_OFF) lampSetModeInternal(MODE_WARM, true);
    else if (currentMode == MODE_WARM) lampSetModeInternal(MODE_OFF, true);
  } else if (wallBtn.wasLongPressed()) {
    if (currentMode != MODE_ALARM) {
      preAlarmMode = (currentMode == MODE_WARM) ? MODE_WARM : MODE_OFF;
      lampSetModeInternal(MODE_ALARM, true);
    } else {
      LampMode restoreMode = (preAlarmMode == MODE_WARM) ? MODE_WARM : MODE_OFF;
      lampSetModeInternal(restoreMode, true);
    }
  }
}

inline void updateWarm() {
  using namespace _lamp;
  uint32_t now = millis();
  if (warmReset) {
    warmReset = false;
    warmStartMs = now;
    warmBootEventsLeft = random8(4, 10);
    warmNextBootEventMs = now + random16(40, 140);
    warmBootEventEndMs = 0;
    warmRunFlickerUntilMs = 0;
    warmRunFlickerDepth = 0;
#if LOG_LAMP_EVENTS
    Serial.print("[WARM] Boot events: ");
    Serial.println(warmBootEventsLeft);
#endif
  }

  uint32_t t = now - warmStartMs;
  const uint16_t BOOT_MS = 1300;
  bool booting = (t < BOOT_MS);
  uint8_t targetBri = MAX_BRIGHTNESS;
  int16_t slowWave = (int16_t)beatsin8(7, 0, 22) - 11;
  int16_t fineWave = (int16_t)beatsin8(17, 0, 10) - 5;
  int16_t noise = (int16_t)random8(0, 5) - 2;
  int16_t bri = (int16_t)targetBri + slowWave + fineWave + noise;

  if (booting) {
    uint16_t tt = (t < (uint32_t)BOOT_MS) ? (uint16_t)t : BOOT_MS;
    uint8_t ramp = map(tt, 0, BOOT_MS, 0, targetBri);
    bri = (int16_t)ease8InOutApprox(ramp);
    if (warmBootEventsLeft > 0 && now >= warmNextBootEventMs) {
      warmBootEventEndMs = now + random16(30, 180);
      warmNextBootEventMs = now + random16(70, 260);
      warmBootEventsLeft--;
    }
    if (now < warmBootEventEndMs) {
      uint8_t r = random8();
      if (r < 190) bri = (bri * (int16_t)random8(0, 75)) / 100;
      else bri += random8(10, 50);
    }
  }

  if (!booting) {
    if (now < warmRunFlickerUntilMs) {
      bri -= random8(0, warmRunFlickerDepth);
      if (random8() < 35) bri -= (warmRunFlickerDepth / 2);
    } else if (random8() < FLICKER_CHANCE_RUN) {
      warmRunFlickerDepth = random8(25, 110);
      warmRunFlickerUntilMs = now + random16(25, 170);
    }
  }

  bri = constrain(bri, 0, MAX_BRIGHTNESS);
  FastLED.setBrightness((uint8_t)bri);
  fill_solid(leds, NUM_LEDS, CRGB(WARM_R, WARM_G, WARM_B));
}

inline void updateAlarm() {
  using namespace _lamp;
  if (alarmReset) alarmReset = false;
  FastLED.setBrightness(MAX_BRIGHTNESS > 15 ? beatsin8(22, 15, MAX_BRIGHTNESS) : MAX_BRIGHTNESS);
  fill_solid(leds, NUM_LEDS, CRGB::Red);
}

inline void updateOff() {
  using namespace _lamp;
  FastLED.setBrightness(MAX_BRIGHTNESS);
  fill_solid(leds, NUM_LEDS, CRGB::Black);
}

inline void lampRenderFrame() {
  uint32_t now = millis();
  if (lampInBlackout(now)) {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    FastLED.show();
    return;
  }

  switch (lampGetMode()) {
    case MODE_WARM: updateWarm(); break;
    case MODE_ALARM: updateAlarm(); break;
    case MODE_OFF: updateOff(); break;
    default: updateOff(); break;
  }

  FastLED.show();
}
