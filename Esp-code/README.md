# ON2COOK Device Firmware README

## Overview
The ON2COOK device is an advanced cooking appliance that combines induction and microwave cooking functionalities, controlled via a sophisticated firmware written for an ESP32-S3-based microcontroller. The firmware, implemented in `ON2COOK_DISPLAY_ENC.cpp`, manages various hardware components, user interfaces, and communication protocols to provide a seamless cooking experience. It supports multiple cooking modes, recipe management, Bluetooth Low Energy (BLE) connectivity, FTP-based file transfers for recipe updates, and dual-path Over-the-Air (OTA) firmware updates — one path via direct BLE transfer and a second, more robust path via Wi-Fi HTTP upload.

This README provides a comprehensive overview of the firmware, detailing its components, modes, functionalities, and implementation specifics. This updated version includes new features such as auto-resume for interrupted recipes, enhanced log file handling via BLE (listing and reading logs), improved file operations for recipes and logs, and a fully overhauled OTA system with Wi-Fi support and WDT-safe BLE chunk queuing.

## Table of Contents
1. [System Architecture](#system-architecture)
2. [Hardware Components](#hardware-components)
3. [Software Components](#software-components)
4. [Operational Modes](#operational-modes)
5. [State Machines](#state-machines)
6. [Key Features](#key-features)
7. [OTA Firmware Updates](#ota-firmware-updates)
8. [File System and Storage](#file-system-and-storage)
9. [BLE Integration](#ble-integration)
10. [FTP Server](#ftp-server)
11. [Error Handling](#error-handling)
12. [Setup and Loop](#setup-and-loop)
13. [Flow Diagram](#flow-diagram)
14. [Dependencies](#dependencies)
15. [Version Information](#version-information)
16. [Usage Instructions](#usage-instructions)
17. [Troubleshooting](#troubleshooting)

---

## System Architecture
The ON2COOK firmware is designed to control an integrated cooking device with the following key components:
- **Induction Cooking Module**: Manages induction-based heating with precise power and time control.
- **Microwave (Magnetron) Module**: Controls microwave heating with power modulation and safety checks.
- **User Interface**: Includes two displays (for induction and microwave), encoders for navigation, and buttons for user input.
- **Sensors**: Monitors temperatures (magnetron, coil, oil, PCB, ambient), current, and voltage.
- **Stirrer and Pump**: Controls a stirrer for mixing and a pump for liquid dispensing (e.g., oil or water).
- **Communication**: Supports BLE for mobile app interaction, FTP for recipe file transfers, and Wi-Fi for OTA firmware updates.
- **Storage**: Uses SD card or SPIFFS for storing logs and recipe files.
- **Real-Time Clock (RTC)**: Tracks time for logging and scheduling.

The firmware is built around a dual state machine architecture, one for induction (`statMachine_Ind`) and one for microwave (`statMachine_Mag`), ensuring independent control of each cooking module while maintaining synchronized operation when needed. New additions include auto-resume logic based on log analysis for handling power interruptions, and a two-phase OTA system that hands off from BLE to Wi-Fi for safe, reliable firmware updates.

---

## Hardware Components
The ON2COOK device interfaces with the following hardware:
- **Microcontroller**: ESP32-S3, handling all processing and communication.
- **Displays**: Two displays (induction and microwave) for showing menus, statuses, and recipe details.
- **Encoders**: Two rotary encoders (`updateEncoderInd`, `updateEncoderMag`) for menu navigation and parameter adjustment.
- **Buttons**: Two buttons (`BUTTON_IND`, `BUTTON_MAG`) with single, double, and long-press detection.
- **Sensors**:
  - ACS712 current sensor (`ACS`) for monitoring magnetron current.
  - NTC thermistors for temperature sensing (magnetron, coil, oil, PCB) using pull-down configuration with beta formula calculations.
  - Pogo pins and limit switches for pan detection and lid status.
- **Other Functionality**:
  - Magnetron control pin (`MAG_PIN`) for microwave activation.
  - Stirrer motor with PWM control for variable speed (Low, Med, High, Vhigh).
  - Pump for liquid dispensing with PWM control.
  - Coil fan for cooling.
- **Storage**: SD card (primary) or SPIFFS (fallback) for logs and recipes.
- **RTC**: DS1307 for timekeeping.
- **Communication**:
  - Wi-Fi for FTP server functionality and Wi-Fi OTA firmware updates.
  - ESP-NOW for potential peer-to-peer communication (e.g., temperature data reception).
  - BLE for mobile app integration and direct BLE OTA firmware transfer.

---

## Software Components
The firmware integrates several libraries and custom modules:
- **Libraries**:
  - `SimpleMenu.h`: Manages menu navigation and display.
  - `PinButton.h`: Handles button press detection (single, double, long).
  - `StateMachine.h`: Implements state machines for induction and microwave control.
  - `ArduinoJson.h`: Parses JSON recipe files.
  - `RTClib.h`: Interfaces with the DS1307 RTC.
  - `WiFi.h`, `esp_now.h`: Enables Wi-Fi and ESP-NOW communication.
  - `WebServer.h`: Hosts the HTTP OTA upload endpoint during Wi-Fi OTA.
  - `ElegantOTA.h`: Handles the HTTP multipart firmware upload and `Update` API integration.
  - `Update.h`: ESP-IDF flash update API used by both BLE and Wi-Fi OTA paths.
  - `FTPServer.h`: Provides FTP server functionality.
  - `ACS712.h`: Interfaces with the current sensor.
  - `SPIFFS.h`, `SD_MMC.h`: Manages file storage.
- **Custom Modules**:
  - `Disp_Controller.h`: Controls display updates.
  - `Encoder_Controller.h`: Manages encoder inputs.
  - `Audio_Controller.h`: Plays audio cues for user interaction.
  - `BLE_Controller.h`: Handles BLE communication, OTA handshake, Wi-Fi OTA server lifecycle, and BLE OTA chunk queue.
  - `VoiceModule_Controller.h`: Manages voice command detection.
  - `Ind_Controller.h`: Controls the induction module.
  - `pins.h`: Defines pin configurations.

New functions include `ListLogFiles()`, `HandleReadLog()`, `HandleAutoResume()`, `ReadLastRecipeLog()`, `startWifiOTA()`, `stopBLECompletely()`, `BleOTA_Begin()`, `BleOTA_EnqueueChunk()`, and `BleOTA_ProcessQueue()`.

---

## Operational Modes
The ON2COOK device supports multiple cooking modes, accessible via the menu system:

1. **Start (Quick Start)**: Allows manual setting of time and power for induction or microwave cooking. Induction: adjustable power (`Ind_Power`) and time (`QuickStartSecs_Ind`). Microwave: adjustable power (`Mag_Power`) and time (`QuickStartSecs_Mag`). Triggered via `DisplayFunc_QuickStart_Ind` or `DisplayFunc_QuickStart_Mag`.
2. **Recipe**: Executes pre-loaded recipes stored as JSON files in `/recipe` directory. Supports up to 100 ingredients and 100 instructions per recipe. Triggered via `DisplayFunc_Recipe_Ind` or `DisplayFunc_Recipe_Mag`.
3. **Fry** (FRYING_DEVICE only): Optimized for frying with temperature control (`Threshold_temp_fry`) and stirrer operation. Triggered via `DisplayFunc_Fry_Ind` or `DisplayFunc_Fry_Mag`.
4. **Bake**: Configured for baking with predefined power and time settings. Triggered via `DisplayFunc_Bake_Ind` or `DisplayFunc_Bake_Mag`.
5. **Grill**: Configured for grilling with power drop after a specified time. Triggered via `DisplayFunc_Grill_Ind` or `DisplayFunc_Grill_Mag`.
6. **Steam**: Configured for steaming with specific power and time settings. Triggered via `DisplayFunc_Steam_Ind` or `DisplayFunc_Steam_Mag`.
7. **Reheat**: Configured for reheating with lower power settings. Triggered via `DisplayFunc_Reheat_Ind` or `DisplayFunc_Reheat_Mag`.
8. **Volume**: Adjusts audio volume (0–10) stored in NVS (`Nvs_VolumeHandler`). Triggered via `DisplayFunc_Volume_Ind` or `DisplayFunc_Volume_Mag`.
9. **Version**: Displays firmware version information. Triggered via `DisplayFunc_Info_Ind` or `DisplayFunc_Info_Mag`.

Each mode is accessible via the `SimpleMenu` system, with separate menus for induction (`MainMenu_Ind`) and microwave (`MainMenu_Mag`).

---

## State Machines
The firmware uses two state machines to manage induction and microwave operations independently:

- **Induction State Machine (`statMachine_Ind`)**: States: Idle, PreQuickStart, QuickStartRun, Volume, Info, RecipeSel, RecipeIngredients, RecipeCooking, Fry, FryCooking, Bake, Steam, Grill, Reheat, PreThreshold, Threshold.
- **Microwave State Machine (`statMachine_Mag`)**: Same states with corresponding functions.
- **State Transitions**: Triggered by button presses, encoder changes, BLE commands, or timer events. Both state machines are explicitly transitioned to `sm_ind_prethreshold` / `sm_mag_prethreshold` (safe idle) at the start of either OTA path to guarantee hardware is not being driven during flash operations.

---

## Key Features
1. **Recipe Management**: Recipes stored as JSON files in `/recipe`. Supports up to 200 recipe files. Each recipe includes ingredients and instructions with parameters like power, time, stirrer speed, and audio cues.
2. **Temperature Monitoring**: NTC thermistors monitor magnetron, coil, oil, and PCB temperatures. Moving average applied to oil temperature in frying mode. Thermal protection triggers a safe state when the transformer exceeds `TEMP_THRESHOLD`.
3. **Stirrer and Pump Control**: Stirrer supports variable speeds (Low: 205, Med: 175, High: 140, Vhigh: 95) via PWM. Pump supports timed operation. Stirrer alternates forward and reverse directions.
4. **Safety Checks**: Pogo pins and limit switches ensure proper pan placement and lid closure before magnetron activation. All PWM outputs (stirrer channels 0–3) are driven to zero at OTA entry.
5. **User Interface**: Dual displays, encoders, and buttons with single/double/long-press detection.
6. **Logging**: Periodic device status logs to SD card. Recipe execution logs in `/log` directory. Enhanced BLE log handling: list files (`ListLogFiles`), read in chunks (`HandleReadLog`).
7. **Auto-Resume**: Automatically resumes the last interrupted recipe on power cycle if the interruption was within 90 seconds and the recipe was not completed or aborted.
8. **OTA Updates**: Full dual-path OTA system — see dedicated section below.
9. **Power Management**: Induction power adjustable, with automatic reduction when microwave is active in DUBAI_DEVICE mode.

---

## OTA Firmware Updates

The ON2COOK device supports two complementary OTA paths. The Android application (`OtaFragment.kt`) negotiates which path to use automatically.

### Overview

| | BLE OTA | Wi-Fi OTA |
|---|---|---|
| **Transport** | BLE GATT characteristic writes | HTTP POST to ESP32 soft-AP |
| **Trigger** | Android sends `OTA:true,SIZE:<n>` | ESP32 replies `USE_WIFI`; Android switches to Wi-Fi |
| **Flash writer** | `BleOTA_ProcessQueue()` in `loop()` | `ElegantOTA` / `Update` inside `WebServer` handler |
| **WDT safety** | One chunk per `loop()` tick with `yield()` | `loop()` parks in OTA-only mode; no other tasks run |
| **Peripheral shutdown** | `Wire.end()`, `Wire1.end()`, all LEDC channels zeroed | Same, done inside `startWifiOTA()` before AP starts |

---

### Phase 1 — BLE Handshake

1. Android opens the file GATT characteristic and writes `OTA:true,SIZE:<firmware_size_bytes>`.
2. The `CharacteristicCallbacks_File::onWrite()` callback on the ESP32 parses the size, sends `USE_WIFI` + `ACK` notifications back to Android, and sets `volatile bool ota_requested = true`. **The callback returns immediately** — no blocking operations, no `xTaskCreate`, no `Update.begin()`.
3. Android receives `USE_WIFI`, disconnects from BLE, connects to the ESP32 soft-AP (`ON2COOK_OTA` / `12345678`), and polls the `GET /` health-check endpoint until it gets `"OTA Ready"` before sending the firmware binary.

> **Why the flag-only approach matters**: Earlier code spawned an `xTaskCreatePinnedToCore` task from inside the BLE callback, which itself called `stopBLECompletely()` — that function spawns another FreeRTOS task (`btStopTask`). Two tasks calling `esp_bluedroid_disable()` simultaneously caused a double-free stack-smash crash. Setting only a `volatile` flag and returning from the callback eliminates this entirely.

---

### Phase 2 — Wi-Fi OTA (loop-driven)

`loop()` checks `ota_requested` as its **absolute first operation**, before `HandleAutoResume()`, `updateEncoderInd()`, or `updateEncoderMag()`. When the flag is set:

```
loop() detects ota_requested = true
  → transition state machines to safe-idle (prethreshold)
  → zero all LEDC PWM outputs (stirrer / pump)
  → call startWifiOTA()
      → Wire.end() + Wire1.end()          (stop I2C — prevents RF conflict on ESP32-S3)
      → zero LEDC channels 0–3            (belt-and-suspenders)
      → vTaskDelay(50ms)                  (let in-flight ISRs drain)
      → stopBLECompletely()               (teardown Bluedroid + BT controller)
      → WiFi.softAP("ON2COOK_OTA", "12345678")
      → delay(2000)                       (AP beacon settle)
      → allocate WebServer on port 80
      → register GET / health-check handler
      → register POST /update firmware handler (ElegantOTA)
  → set ota_mode = true
```

While `ota_mode` is `true`, `loop()` executes only:

```cpp
if (ota_mode) {
    if (otaServer != nullptr)
        otaServer->handleClient();
    yield();
    delay(10);
    return;   // ALL other loop body skipped
}
```

This means encoders, displays, I2C, state machines, stirrer logic, and sensor reads are completely stopped during the flash operation, eliminating the stack overflow that occurred when those subsystems ran concurrently with the HTTP OTA server.

When the Android app POSTs the firmware binary:
- ElegantOTA / `Update.write()` receives and flashes each chunk.
- On completion, ElegantOTA calls `Update.end(true)` and `ESP.restart()`.

---

### Phase 2 (alternative) — Direct BLE OTA

If the Android application sends the firmware binary directly over BLE instead of switching to Wi-Fi (e.g., older app version or user preference), the firmware uses a **FreeRTOS queue** to decouple chunk receipt from flash writes.

**Root cause of the previous WDT crash**: `Update.write()` is a flash operation taking 5–50 ms per call. For a 1.7 MB firmware (~1,100 chunks), executing it directly inside `onWrite()` kept the BLE RTOS task (Core 0) busy for several seconds. The watchdog on Core 1 was never fed → `Interrupt WDT timeout on CPU1`.

**The queue-based fix**:

```
BLE onWrite callback (Core 0)
  → memcpy chunk into OtaChunk struct
  → xQueueSend(s_ota_queue, &chunk, 0)   ← returns in <1 ms, no flash I/O
  → notify Android "ACK"
  → return

loop() (Core 1), while OTA_update == 1:
  → BleOTA_ProcessQueue()
      → xQueueReceive (non-blocking)
      → magic-byte scan on first chunk
      → Update.write(buf, len)            ← flash I/O here, WDT fed between chunks
      → Serial.printf("wr %u/%u\n", ...)
  → yield()
  → delay(5)
  → return                                ← all other loop body skipped
```

Key API (implemented in `BLE_Controller.cpp`):

- `BleOTA_Begin(uint32_t total_size)` — called once from `loop()` when `OTA_update` first goes high. Initialises the `QueueHandle_t` (depth 8, chunk size 512 B), resets state, calls `Update.begin()`.
- `BleOTA_EnqueueChunk(const uint8_t *data, uint16_t len, bool is_end)` — called from BLE `onWrite()` callback. Zero flash I/O; copies bytes into the queue with a 0-tick timeout.
- `BleOTA_ProcessQueue()` — called once per `loop()` tick. Dequeues one chunk, performs the magic-byte scan, calls `Update.write()`. When the `is_end` sentinel arrives (Android sends `COMPLETE`), calls `Update.end(true)` and `ESP.restart()`.

---

### Volatile Flag Discipline

All flags shared between BLE RTOS callbacks (Core 0) and `loop()` (Core 1) are declared `volatile`:

```cpp
volatile bool OTA_update    = 0;
volatile bool ota_start     = 0;
volatile bool ota_requested = false;
volatile bool ota_mode      = false;
```

Without `volatile`, the compiler is permitted to keep the old value in a CPU register and `loop()` on Core 1 never observes the write made by a Core 0 callback.

---

### Android-side Flow (`OtaFragment.kt`)

The Android application handles both OTA paths:

1. Sends `OTA:true,SIZE:<n>` over BLE and waits for `USE_WIFI` notification.
2. On receiving `USE_WIFI`, disconnects from BLE and connects to the `ON2COOK_OTA` soft-AP using a pinned `SSLSocketFactory` (bypasses system Wi-Fi for the upload network).
3. Polls `GET http://192.168.4.1/` with a 12-second initial delay (allows `stopBLECompletely()` + AP init to complete) and retries until `"OTA Ready"` is received.
4. POSTs the firmware binary as a multipart form upload to the `/update` endpoint.
5. Displays a progress bar and handles success/failure responses.

No changes to `OtaFragment.kt` are required; the existing implementation is compatible with this firmware.

---

### OTA Sequence Diagram

```
Android App                           ESP32-S3
    |                                     |
    | BLE write "OTA:true,SIZE:1796128"-->|
    |                                     | set ota_requested=true (volatile)
    |<-- BLE notify "USE_WIFI" -----------|
    |<-- BLE notify "ACK" ----------------|
    |                                     |
    | [loop() sees ota_requested]         |
    |                                     | stop state machines
    |                                     | zero PWM outputs
    |                                     | Wire.end() / Wire1.end()
    |                                     | stopBLECompletely()
    |                                     | WiFi.softAP("ON2COOK_OTA")
    |                                     | WebServer on port 80
    |                                     | ota_mode = true
    |                                     |
    | [connect to ON2COOK_OTA AP]         |
    |-- GET http://192.168.4.1/ --------->|
    |<-- 200 "OTA Ready" -----------------|
    |                                     |
    |-- POST /update (firmware binary) -->|
    |                                     | ElegantOTA streams to flash
    |                                     | Update.end(true)
    |<-- 200 OK --------------------------|
    |                                     | ESP.restart()
```

---

## File System and Storage
- **Primary Storage**: SD card (`SD_MMC`) for logs and recipes.
- **Fallback Storage**: SPIFFS if SD card is unavailable (`checkSDCard`).
- **Directories**: `/recipe` for recipe JSON files; `/log` for device and recipe logs.
- **File Operations**: `Read_RecipesAvailable`, `Recipe_ReadFileIntoBuf`, `UpdateLog`, `ls_file`, `read_file1`, `openfile`, `ListLogFiles`, `ListRecipeFiles`, `HandleReadLog`.

---

## BLE Integration
- **Functionality**: Enables remote control and monitoring via a mobile app.
- **Callbacks**: `BLE_RecipeSelCallback`, `BLE_IndQuickStartCallback`, `BLE_MagQuickStartCallback`, `BLE_FryQuickStartCallback`, `FetchCurStatusOfDevice`.
- **Flags**: `BLE_Connected`, `BLE_StateChanged`, `flag_BleButtonPressed`, `flag_BleMagPause`, etc.
- **Data Transfer**: Sends logs and recipe lists; receives recipe files and commands; sends log content in chunks; handles OTA handshake (`USE_WIFI` / `ACK` notifications).
- **OTA Integration**: The file characteristic `onWrite()` callback handles the `OTA:true,SIZE:<n>` handshake and BLE firmware chunk enqueueing (see OTA section).

---

## FTP Server
- **Functionality**: Allows recipe file uploads via FTP when `flag_ftpserveron` is set.
- **Implementation**: Initialized with `FTPServer_init` using Wi-Fi credentials. Handles transfers with `ftpSrv.handleFTP()`.
- **Usage**: Activated via BLE command; sends IP address to app. Deinitialized when `flag_ftpserveron` is cleared.

> Note: The FTP server and Wi-Fi OTA cannot be active simultaneously — both use `WiFi.mode()`. The OTA path takes precedence and does not set `flag_ftpserveron`.

---

## Error Handling
- **Magnetron Errors** (`MagErrors` enum): `MagError_OK`, `MagError_LID_OPEN`, `MagError_NOPAN`, and others.
- **NVS Storage**: Stores error counts (`err_no`, `errcount`, `errgen`) and device on-count (`dev_oncount`).
- **Safety Checks**: `Check_LimitandPogoPins` before magnetron activation. Voltage and current monitoring.
- **OTA Errors**: `Update.printError(Serial)` on any `Update.begin()` or `Update.write()` failure. BLE OTA queue full logs a drop warning and relies on Android retry logic. Wi-Fi OTA errors are returned as HTTP 500 responses to the Android app.

---

## Setup and Loop

### Setup (`setup`)
- Initializes serial, ESP-NOW, and debug logging.
- Configures SD card or SPIFFS.
- Sets up all GPIO pins (buttons, pogo pins, limit switches, stirrer, pump, magnetron).
- Initializes BLE, displays, encoders, audio, and induction controllers.
- Configures RTC and sets system time.
- Initializes state machines and menus.
- Reads available recipes.
- Checks for auto-resume eligibility by reading the last recipe log (`ReadLastRecipeLog`).

### Loop (`loop`)
The first operations in `loop()` are the OTA gates — they must precede all hardware access:

1. **OTA Gate 1 — Wi-Fi OTA trigger**: If `ota_requested` is true, stops state machines and PWM outputs, calls `startWifiOTA()`, sets `ota_mode = true`.
2. **OTA Gate 2 — Wi-Fi OTA serve**: If `ota_mode` is true, calls `otaServer->handleClient()`, `yield()`, `delay(10)`, and `return`. All normal loop body is skipped.
3. **OTA Gate 3 — BLE OTA queue drain**: If `OTA_update` is true, calls `BleOTA_Begin()` on first entry then `BleOTA_ProcessQueue()` each tick, `yield()`, `delay(5)`, and `return`.

After the OTA gates, normal operation continues:
- `HandleAutoResume()`, `updateEncoderInd()`, `updateEncoderMag()`
- SD card status check every 5 seconds.
- Serial debug commands (`'1'`, `'0'`, `'s'`).
- Log updates every 10 seconds in idle mode.
- File operations (read logs, list files, open recipe files).
- FTP server handling when active.
- State machines (`statMachine_Ind.run()`, `statMachine_Mag.run()`).
- Display and audio updates.
- Stirrer and pump management.
- NTC sensor reads and thermal protection checks.
- BLE command and status processing.

---

## Flow Diagram

```
+-------------------+
|      Power On     |
| - Read Last Log   |
| - Check Auto-Resume|
+-------------------+
          |
          v
+-------------------+
|      Setup        |
| - Init hardware   |
| - Init state      |
|   machines        |
| - Load recipes    |
+-------------------+
          |
          v
+--------------------------------------------+
|                   Loop                     |
|                                            |
|  [OTA Gate 1] ota_requested?               |
|    yes → stop HW → startWifiOTA()          |
|          ota_mode=true                     |
|                                            |
|  [OTA Gate 2] ota_mode?                    |
|    yes → handleClient() → yield → RETURN   |
|                                            |
|  [OTA Gate 3] OTA_update?                  |
|    yes → BleOTA_ProcessQueue() → RETURN    |
|                                            |
|  Normal operation:                         |
|  - HandleAutoResume / Encoders             |
|  - SD check / Serial cmds / Logs           |
|  - FTP server                              |
|  - stateMachine_Ind + stateMachine_Mag     |
|  - Display / Audio / Stirrer / Pump        |
|  - NTC sensors / Thermal protection        |
|  - BLE status updates                      |
+--------------------------------------------+
          |
          v
+-------------------+         +-------------------+
|  Induction State  |<------->|  Microwave State  |
|  Machine          |         |  Machine          |
|  - Idle           |         |  - Idle           |
|  - QuickStart     |         |  - QuickStart     |
|  - Recipe         |         |  - Recipe         |
|  - Fry (if enabled)|        |  - Fry (if enabled)|
|  - Bake / Grill   |         |  - Bake / Grill   |
|  - Steam / Reheat |         |  - Steam / Reheat |
|  - Volume / Info  |         |  - Volume / Info  |
|  - PreThreshold   |         |  - PreThreshold   |
|  - Threshold      |         |  - Threshold      |
+-------------------+         +-------------------+

+-------------------+         +-------------------+
|    Wi-Fi OTA      |         |    BLE OTA        |
|  Soft-AP mode     |         |  Queue mode       |
| "ON2COOK_OTA"     |         |  (BleOTA_*)       |
|  ElegantOTA HTTP  |         |  Update.write()   |
|  All HW stopped   |         |  in loop() only   |
+-------------------+         +-------------------+
```

---

## Dependencies
- **Arduino Libraries**: `ArduinoJson` (v6.x), `RTClib`, `WiFi`, `esp_now`, `FS`, `SPIFFS`, `SD_MMC`, `WebServer`, `ElegantOTA`, `Update`.
- **Custom Libraries**: `SimpleMenu.h`, `PinButton.h`, `StateMachine.h`, `Disp_Controller.h`, `Encoder_Controller.h`, `Audio_Controller.h`, `BLE_Controller.h`, `VoiceModule_Controller.h`, `Ind_Controller.h`, `FTP_server.h`, `ACS712.h`, `Debug.h`.
- **Hardware Requirements**: ESP32-S3 microcontroller, SD card module, DS1307 RTC, ACS712 current sensor, NTC thermistors, PWM-capable pins for stirrer and pump.

---

## Version Information
- Firmware version accessible via the "Version" menu option.
- Conditional compilation flags:
  - `FRYING_DEVICE`: Adds Fry mode.
  - `DUBAI_DEVICE`: Induction power adjustment when microwave active.
  - `POGO_PIN_USED`: Enables pogo pin pan detection.
  - `ESP_NOW`: Enables ESP-NOW communication.
  - `DEBUG_ENABLE`: Enables debug logging.
- **Update history**:
  - Auto-resume (December 2025).
  - Enhanced BLE log handling — listing and chunked reading.
  - Improved recipe file opening via BLE.
  - Wi-Fi OTA with `ElegantOTA` + `WebServer` soft-AP (2026).
  - BLE OTA WDT fix via FreeRTOS chunk queue (2026).
  - `volatile` flag discipline for all cross-core OTA flags (2026).

---

## Usage Instructions
1. **Power On**: Connect device to power. Ensure SD card is inserted. Device checks for auto-resume and resumes if eligible.
2. **Menu Navigation**: Use encoders to scroll; press buttons for selection (single), exit (double), or reset (long press).
3. **Quick Start**: Select "Start" → adjust time and power → press to start.
4. **Recipe Mode**: Select "Recipe" → choose a recipe → follow ingredient prompts → cooking begins.
5. **Fry Mode**: Select "Fry" → set parameters → monitor temperature and stirrer.
6. **BLE Control**: Connect via BLE app → select recipes, start modes, request logs, or initiate OTA.
7. **Wi-Fi OTA Update**:
   - Open the OTA screen in the Android app.
   - Select the firmware `.bin` file.
   - Tap "Start Update" — the app sends the OTA handshake over BLE.
   - The device replies `USE_WIFI`; the app disconnects from BLE and connects to the `ON2COOK_OTA` Wi-Fi network (password: `12345678`).
   - The app polls the device until ready, then uploads the firmware.
   - The device flashes and reboots automatically. Do not power off during this process.
8. **FTP Recipe Upload**: Enable FTP via BLE command → upload recipe JSON files to `/recipe`.
9. **Log Access**: Request logs via BLE to view device and recipe logs. List logs and read specific files in chunks.

---

## Troubleshooting
- **SD Card Failure**: Check insertion and FAT32 format. Ensure `/recipe` and `/log` directories exist. Fallback to SPIFFS occurs automatically.
- **BLE Connection Issues**: Verify BLE initialisation (`Init_BLE`). Check `blename` in NVS. Ensure app compatibility.
- **Magnetron Errors**: `MagError_LID_OPEN` — close the lid. `MagError_NOPAN` — ensure a compatible pan is placed correctly.
- **Temperature Anomalies**: Verify NTC sensor connections. Check calibration in `ntc_read`. If transformer reads `nan` or >400°C at boot, check NTC wiring — thermal protection will trigger immediately on invalid readings.
- **Button/Encoder Issues**: Ensure proper debouncing. Check pin configurations in `pins.h`.
- **Auto-Resume Failure**: Verify daily recipe log exists. Ensure time difference is within 90 seconds and status is eligible. Check that the recipe name matches available recipes.
- **Wi-Fi OTA fails to start**:
  - Ensure the Android app has Wi-Fi permissions and location permission (required for Wi-Fi scan/connect on Android 10+).
  - Wait at least 15 seconds after tapping "Start Update" before assuming failure — BLE teardown and AP init take up to 10 seconds.
  - Verify the phone connected to `ON2COOK_OTA` and not a remembered home network.
  - Check serial output for `AP IP: 192.168.4.1` confirmation.
- **Wi-Fi OTA crashes with stack overflow**: Confirm the three OTA gates are the first operations in `loop()`, before `HandleAutoResume()` and encoder updates. Any I2C or peripheral call before `ota_mode` is checked can cause the overflow.
- **BLE OTA crashes with `Interrupt WDT timeout on CPU1`**: Confirm `Update.write()` is **not** called directly inside any BLE `onWrite()` callback. All flash writes must go through `BleOTA_EnqueueChunk()` → `BleOTA_ProcessQueue()` in `loop()`.
- **OTA progress stalls at 0%**: The Android app may have sent the binary before the ESP32 HTTP server was ready. The health-check polling (`GET /`) handles this, but if disabled or timing out too quickly, increase the initial delay in `OtaFragment.kt` beyond 12 seconds.
