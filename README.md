# ESP32 Diorama Lights & Motorized Door Module

**Wall lamp with warm flicker and red alarm mode, plus a motorized door**, running on battery and reporting wirelessly over ESP-NOW to the diorama's audio server and control terminal.

▶️ **See it working:** [watch the build videos on YouTube](https://www.youtube.com/@RedRocket_ArtStudio/videos)
<!-- Add a GIF or photo here: ![demo](docs/demo.gif) -->

Part of the living diorama series on [RedRocket_Art Studio](https://www.youtube.com/@RedRocket_ArtStudio).

## What it does
- 💡 **WS2812 wall lamp** (FastLED): WARM with natural flicker, ALARM, OFF
- 🚪 **Motorized door**: open / close / stop with a safe state machine and error handling
- 📡 **ESP-NOW**: sends lamp and door events (with retries, ACK tracking and a heartbeat) so the audio server plays the matching sound
- 🔋 **Battery telemetry**: INA219 + a measured charge curve for a Samsung 18650 35E (1S Li-ion)
- 🛡️ Watchdog, startup self-test, readable serial diagnostics

## Hardware
- ESP32-S3 board (4 MB flash)
- WS2812 LEDs
- Door motor + driver
- INA219 current sensor
- 1S Li-ion 18650 + boost converter(s)
- Push buttons

## Build
1. Arduino IDE, board **ESP32S3 Dev Module**, Flash 4MB, USB CDC On Boot: Enabled
2. Libraries: FastLED, Adafruit INA219
3. Pins and options: `project_config.h`
4. Open `Lamps_and_Door_Module.ino`, flash

## Works together with
- [Audio Server](https://github.com/RedRocketArtStudio/ESP32-Diorama-Audio-Server): plays the sounds
- [Retro Terminal Gen2](https://github.com/RedRocketArtStudio/ESP32-Retro-Terminal-AMOLED): central control screen

## 📘 Want to build the whole thing?
The **full step-by-step build guide** (wiring, parts, door mechanism, assembly, debugging) is on Patreon, **chapter 1 is free**:
👉 https://www.patreon.com/RedRocket_ArtStudio

## License
Code: MIT. Inspired by retro-futuristic wasteland games; not affiliated with or endorsed by any game publisher.
