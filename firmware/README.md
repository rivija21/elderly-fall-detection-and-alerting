# Non-Invasive Elderly Fall Detection Unit — Firmware (`r5.1`)

Firmware for the ESP32-based privacy-preserving bathroom fall detection and alerting unit (`fall_detection.cpp`).  
Combines a **DFRobot SEN0623 (60 GHz mmWave)** radar sensor, **VL53L1X Time-of-Flight (ToF)** ceiling-height sensor, **INMP441 I2S microphone** with **Edge Impulse** keyword spotting for verbal fall cancellation, **MAX98357A I2S speaker**, and a **SIM800L GSM module** for SMS alerts and remote configuration.

---

## Hardware & Pin Mapping

| Peripheral | Interface | Pin(s) | Notes |
| :--- | :--- | :--- | :--- |
| **SEN0623 (60 GHz mmWave)** | UART (`Serial1`, 115200) | `RX: 26`, `TX: 25` | `PIN_RADAR_EN` defined as `GPIO_NUM_18` *(unused)* |
| **SIM800L GSM Module** | UART (`Serial2`, 9600) | `RX: 16`, `TX: 17` | `PIN_SIM_RING`: `GPIO_NUM_35` (Active LOW ISR); `PIN_SIM_EN`: `GPIO_NUM_21` *(unused)* |
| **PIR Sensor** | Digital Input | `GPIO_NUM_34` (Active HIGH) | Defined as wake-up source *(unused in current revision)* |
| **VL53L1X ToF Sensor** | I2C (`Wire`) | Default ESP32 I2C pins | Used at boot and via `height=?` SMS command |
| **INMP441 Microphone** | I2S RX (`I2S_NUM_1`) | `BCLK: 14`, `WS: 27`, `DIN: 32` | Used for Edge Impulse verbal cancellation |
| **MAX98357A Speaker Amp** | I2S TX | `BCLK: 5`, `LRC: 2`, `DIN: 33`, `SD_MODE: 4` | Plays `/setup.wav`, `/message.wav`, `/cancel.wav` from LittleFS |
| **NeoPixel Status LEDs** | RMT (4x GRB) | `DATA_PIN: 19` | `0`: Power (Red), `1`: Cellular OK (Green), `2`: Presence (Green), `3`: Fall (Green) |

---

## Runtime Flow

1. **Initialization (`initializesystem`)**:
   - Disables Wi-Fi and Bluetooth (`WIFI_OFF`, `btStop()`).
   - Attaches a falling-edge interrupt on `PIN_SIM_RING` (`GPIO 35`) to flag `smsPending`.
   - Measures mounting height once via VL53L1X ToF (defaults to `270 cm` if unavailable) and configures the SEN0623 in `eFallingMode`.
   - Initializes SIM800L (`AT+GSMBUSY=1`, text mode `AT+CMGF=1`, clears existing SMS with `AT+CMGD=1,4`, checks `AT+CREG?`).
   - Mounts LittleFS and plays `/setup.wav` if present.
2. **Polling Loop (`loop`)**:
   - Checks `smsPending` and processes incoming SMS commands.
   - Polls `hu.smHumanData(hu.eHumanPresence)` every `100 ms`.
3. **Occupancy & Fall Handling (`handleBathroomOccupancy`)**:
   - Continuously checks presence and `hu.getFallData(hu.eFallState)`.
   - Uses a 2-second re-check debounce before declaring the bathroom unoccupied.
   - On fall detection: plays `/message.wav`, runs `verifyFallWithAudio()` for **10 seconds**, and checks Edge Impulse classification index `0` (`> 0.75` confidence) to cancel the alert.
   - If not canceled, plays nothing extra and sends SMS alerts to `phone1` and `phone2` (if configured). If canceled, plays `/cancel.wav`.

---

## Remote SMS Commands

Send an SMS to the unit's SIM card. The firmware reads slot `1` (`AT+CMGR=1`), replies to the sender, and wipes all messages (`AT+CMGD=1,4`).

| Command | Action |
| :--- | :--- |
| `height=?` | Triggers a ToF reading and replies with current measured height and active radar height. |
| `height=<cm>` | Manually sets `height` and pushes it to the SEN0623 (`dmInstallHeight`). |
| `phone1=<number>` | Sets primary emergency alert phone number (max 14 chars). |
| `phone2=<number>` | Sets secondary emergency alert phone number (max 14 chars). |
| `location=<name>` | Updates the location string used in alert SMS messages (default: `bathroom`). |
| `help` | Replies with the list of supported commands. |

---

## Known Limitations, Loopholes & Fallbacks

### 1. Power Management (Not Implemented)
* **No Sleep Modes Active:** Although `driver/rtc_io.h`, `PIN_PIR` (`GPIO 34`), `PIN_SIM_RING` (`GPIO 35`), `PIN_RADAR_EN` (`GPIO 18`), and `PIN_SIM_EN` (`GPIO 21`) are declared, **none of the sleep or power-gating routines are implemented** in `r5.1`.
* **Always-On Draw:** The ESP32, SEN0623 mmWave radar, SIM800L GSM module, and NeoPixel LEDs remain continuously powered and actively polling. (Wi-Fi and Bluetooth are turned off at boot.)

### 2. Built-in Fallbacks
* **Audio Buffer Allocation Failure:** If `microphone_inference_start()` fails to allocate DMA/heap buffers, `verifyFallWithAudio()` returns `false` and **defaults to a confirmed fall** so an alert is still dispatched rather than silently dropped.
* **ToF Sensor Init Failure:** If the VL53L1X fails to initialize at boot, the system silently falls back to the hardcoded default `height = 270` cm.
* **Presence Debounce:** When `eHumanPresence` drops to `0`, the unit waits `2000 ms` and re-reads the sensor once before exiting occupancy mode to mitigate brief false negatives.
* **Missing Audio Assets / LittleFS Failure:** If LittleFS fails to mount or a `.wav` file is missing, `playAudioFile()` returns silently without blocking fall detection or SMS alerts.

### 3. Code Bugs & Loopholes to Watch
* **Duplicate Macro Definition:** `PIN_SIM_RING` is `#define`d twice in the header section.
* **Volatile Configuration (No NVS/EEPROM):** `phone1`, `phone2`, `height`, and `location` are stored in RAM only. **On reboot/power loss, `phone1` and `phone2` reset to empty strings (`""`)**, meaning no SMS alerts will be sent until reconfigured via SMS.
* **Empty Alert Recipients Silent Fail:** If both `phone1` and `phone2` are unset (`strlen < 5`), the fallback `if` block after a confirmed fall is empty—no warning is logged or signaled.
* **Infinite Boot Loops:** `while (hu.begin() != 0)` and `while (hu.configWorkMode(...) != 0)` block indefinitely with no watchdog or retry limit if the SEN0623 is disconnected or unresponsive.
* **Unbounded `VL53L1X` Boot Wait:** `while (!distanceSensor.checkForDataReady())` has no timeout during `initializesystem()`.
* **`height=?` Logic Bug in `handleIncomingSMS()`:** Inside the `while (!distanceSensor.checkForDataReady())` loop, `distanceSensor.clearInterrupt()` and `stopRanging()` are called on every iteration, and lines immediately after the loop overwrite `replyMessage` even if a timeout occurred.
* **Blocking Delays & ISR Safety:** Heavy use of `delay()` (up to 6 seconds during `sendSMS`) blocks radar polling. Additionally, `AT+CMGD=1,4` deletes *all* SMS slots after processing slot `1`, so concurrent incoming commands can be lost.
* **Fixed Audio Inference Class:** `verifyFallWithAudio()` checks `result.classification[0].value > 0.75`. If the Edge Impulse model labels are reordered, index `0` may not correspond to the cancellation keyword.
* **Hardcoded Speaker / Mic Shutdown:** `i2s_init_mic()` does not return an error to abort `capture_samples` if `i2s_driver_install` fails.

---

## Planned Updates (from inline TODOs)
* Implement ESP32 light/deep sleep wake-up via `PIN_PIR` (`GPIO 34`) and `PIN_SIM_RING` (`GPIO 35`).
* Add MOSFET/EN-pin power gating using `PIN_RADAR_EN` (`GPIO 18`) and `PIN_SIM_EN` (`GPIO 21`).
* Persist `phone1`, `phone2`, `height`, and `location` to ESP32 NVS (`Preferences`).
