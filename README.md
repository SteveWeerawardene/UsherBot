# UsherBot (v3) — Autonomous Stage Usher Robot

**Developed by Path Finders | NSBM Green University**

UsherBot is a 4-foot-tall, 15 kg autonomous stage usher robot engineered to welcome VIPs, carry award trays, follow stage lines, avoid obstacles, and be monitored/controlled wirelessly from a smartphone dashboard and an onboard TFT touchscreen.

> **Current Release Note:** This repository contains the dual-ESP32 firmware (**ESP-MAIN** and **ESP-AUX**) using the `0xA7` ESP-NOW protocol. **ESP-CAM** vision integration and battery-voltage divider monitoring have been omitted from this release and are planned for a future update.

---

## System Architecture

UsherBot splits real-time motion control and human-machine interaction across two **ESP32 DevKit V1 (30-pin)** boards communicating over **ESP-NOW (Wi-Fi Channel 1)**.

| Node | Role |
| :--- | :--- |
| **ESP-MAIN** | BTS7960 motor drive, soft-start/obstacle ramping, HC-020K wheel encoders & odometry, PCF8574T 8-bit IR line-following array (with power-saving IR enable), dual E18-D80NK obstacle sensors, HX711 award-tray load cell, hardware/software E-Stop, and ESP-NOW telemetry TX. |
| **ESP-AUX** | `UsherBot` Wi-Fi SoftAP hotspot, LittleFS web dashboard & WebSocket server (`/ws`), 4-page 320×240 SPI/parallel TFT touch UI, SD card CSV telemetry logging & PNG boot logo, persistent VIP queue, and ESP-NOW command TX. |

```text
  [Smartphone Web UI]
          │  Wi-Fi SoftAP ("UsherBot") + WebSocket (/ws)
          ▼
     [ESP-AUX] ── 4-Page TFT Touch UI + SD Card Logger + VIP Queue
          │  ESP-NOW (Ch 1, Magic 0xA7)
          │  AUX -> MAIN: 3 bytes every 100 ms
          │  MAIN -> AUX: 10 bytes every 200 ms
          ▼
     [ESP-MAIN] ── Motors (BTS7960) │ Encoders (HC-020K)
                   Line Array (MD0167 via PCF8574T)
                   Obstacles (2x E18-D80NK) │ Tray (HX711) │ E-Stop
```

---

## Hardware & Mechanical Specifications

* **Microcontrollers:** 2× ESP32 DevKit V1 (30-Pin)
* **Chassis:** 1.5 × 2 ft base, 4 ft tall, 15 kg total weight, 2.5–3 ft payload bay
* **Drive Train:** JGB37-550 80 RPM DC gear motors, 7 cm diameter wheels, dual BTS7960 H-bridge motor drivers
* **Odometry:** 2× HC-020K optical wheel encoders (20 ticks/rev)
* **Line Following:** 8-bit MD0167 IR sensor array via PCF8574T I²C expander (`0x20`)
* **Obstacle Avoidance:** 2× E18-D80NK infrared proximity sensors (active `LOW`)
* **Payload Detection:** 10 kg load cell + HX711 24-bit ADC module (`50 g` detection threshold)
* **Power & Safety:** 3S lithium-ion pack with 40A HW-287 BMS, 5V buck converter (`→ VIN`), dual-pole latching E-Stop switch (Pole 1 gates `MOTORS_EN`, Pole 2 wired for `ESTOP_SENSE_PIN`)
* **Display & Storage:** 320×240 parallel TFT display with 4-wire resistive touch (`TFT_eSPI`), microSD card module

---

## Pinout & Wiring

### ESP-MAIN (Controller Board)

*Power: 5V Buck → `VIN`*

| Subsystem | Function / Signal | ESP32 GPIO | Notes |
| :--- | :--- | :---: | :--- |
| **Left BTS7960** | `LEFT_LPWM` | `25` | Reverse PWM |
| **Left BTS7960** | `LEFT_RPWM` | `26` | Forward PWM |
| **Right BTS7960** | `RIGHT_LPWM` | `32` | Reverse PWM |
| **Right BTS7960** | `RIGHT_RPWM` | `33` | Forward PWM |
| **Motor Enable** | `MOTORS_EN` | `27` | Shared enable via E-Stop NC Pole 1 |
| **Wheel Encoders** | `ENCODER_LEFT_PIN` | `34` | Input-only, `RISING` ISR |
| **Wheel Encoders** | `ENCODER_RIGHT_PIN` | `35` | Input-only, `RISING` ISR |
| **I²C Line Array** | `I2C_SDA_PIN` | `21` | PCF8574T (`0x20`), 400 kHz |
| **I²C Line Array** | `I2C_SCL_PIN` | `22` | PCF8574T (`0x20`), 400 kHz |
| **IR Power Control** | `LINE_IR_EN_PIN` | `16` | `HIGH` in Auto, `LOW` in Manual (~140 mA saved) |
| **Obstacle Sensors** | `OBSTACLE_LEFT_PIN` | `14` | E18-D80NK, `INPUT_PULLUP` (`LOW` = blocked) |
| **Obstacle Sensors** | `OBSTACLE_RIGHT_PIN` | `13` | E18-D80NK, `INPUT_PULLUP` (`LOW` = blocked) |
| **Emergency Stop** | `ESTOP_SENSE_PIN` | `4` | NC switch to `GND` (enable via `ENABLE_SOFTWARE_ESTOP`) |
| **HX711 Load Cell** | `HX711_DT_PIN` | `19` | Data input |
| **HX711 Load Cell** | `HX711_SCK_PIN` | `18` | Clock output |

### ESP-AUX (UI, Web & Logging Board)

| Subsystem | Function / Signal | ESP32 GPIO | Notes |
| :--- | :--- | :---: | :--- |
| **Resistive Touch** | `YP` | `32` | Shared with parallel LCD lines |
| **Resistive Touch** | `XM` | `33` | Shared with parallel LCD lines |
| **Resistive Touch** | `YM` | `14` | Shared with parallel LCD lines |
| **Resistive Touch** | `XP` | `13` | Shared with parallel LCD lines |
| **SD Card (SPI)** | `SD_CS_PIN` | `5` | Chip Select |
| **SD Card (SPI)** | `SD_SCK_PIN` | `15` | SPI Clock |
| **SD Card (SPI)** | `SD_MISO_PIN` | `34` | SPI MISO (input-only) |
| **SD Card (SPI)** | `SD_MOSI_PIN` | `23` | SPI MOSI |

> **TFT Display:** Configure your 8-bit parallel TFT pins (`TFT_CS`, `TFT_DC`, `TFT_WR`, `TFT_D0`–`D7`, etc.) inside the `TFT_eSPI` library's `User_Setup.h`.

---

## ESP-NOW Protocol (`0xA7`)

Both boards operate on **Wi-Fi Channel 1**. The packed structs must remain byte-for-byte identical in both sketches.

### `AuxToMainPacket` (3 bytes, sent every `100 ms`)
```cpp
typedef struct __attribute__((packed)) {
  uint8_t magic;     // 0xA7
  bool    autoMode;  // true = Auto Line Follow, false = Manual Web Drive
  uint8_t driveDir;  // 0=STOP, 1=FWD, 2=BWD, 3=LEFT, 4=RIGHT
} AuxToMainPacket;
```

### `MainToAuxPacket` (10 bytes, sent every `200 ms`)
```cpp
typedef struct __attribute__((packed)) {
  uint8_t magic;       // 0xA7
  bool    autoMode;
  uint8_t state;       // IDLE, FOLLOWING, MANUAL, OBSTACLE, MARKER, LINE_LOST, LINK_LOST
  bool    hasLoad;     // true when loadReading >= 50.0 g
  bool    obstacle;    // true when left or right E18-D80NK reads LOW
  uint8_t irBits;      // raw 8-bit PCF8574T reading
  float   loadReading; // filtered tray weight in grams
} MainToAuxPacket;
```

### Safety & Failsafes
* **Web Manual Timeout (ESP-AUX):** Stops if no `DRIVE` command repeats within `600 ms`, or if WebSocket clients drop to `0`.
* **ESP-NOW Failsafe (ESP-MAIN):** Stops motors in Manual mode if no packet arrives from ESP-AUX within `500 ms`.
* **Link Lost (ESP-AUX):** Flags `ROBOT OFFLINE` on the UI if no telemetry arrives for `1500 ms`.
* **Software E-Stop:** Tapping the red `STOP` button on any TFT page switches to Manual, sets `DIR_STOP`, and sends the stop packet 3 times.
* **Obstacle Stopping:** Either E18-D80NK sensor triggering `LOW` overrides forward targets to `0` using a faster deceleration ramp (`OBSTACLE_RAMP_STEP = 15`).

---

## Touchscreen UI & Web Dashboard

### TFT Pages (320×240 Landscape)
Tap the **mode pill** in the top header to toggle `AUTO` / `MANUAL`. The red **STOP** button stays at the bottom-left on every page.
1. **MAIN:** Robot status, big centered VIP name (`NOW WELCOMING`), queue counter (`< PREV`, `NEXT >`, `INFO`).
2. **INFO:** State, mode, packet count, tray load status/weight, obstacle status, and live 8-bit IR bar (`IR1`–`IR8`).
3. **WEB:** Robot & website link status, connected phone count, hotspot IP, and inline VIP queue arrows (`<` / `>`).
4. **LOG:** SD card capacity, log file size, session stats (rows logged, max load, packets, E-stops, obstacles), last 4 log entries, and `RECAL` touch recalibration button.

### WebSocket API (`ws://192.168.4.1/ws`)
Connect to Wi-Fi SSID **`UsherBot`** (default password in sketch: `usherbot123` — **change before event deployment**).

* **Outbound JSON (`ESP-AUX` → Browser):**
  * `STATE`: `{"type":"STATE","index":0,"auto":false,"list":["VIP 1","VIP 2"]}`
  * `TELEMETRY`: `{"type":"TELEMETRY","hasLoad":false,"obstacle":false,"robot":true,"state":"IDLE"}`
* **Inbound Commands (Browser → `ESP-AUX`):**
  * `MODE` (`auto`: bool or `value`: `"AUTO"`/`"MANUAL"`)
  * `ESTOP`
  * `DRIVE` (`dir`: `"FORWARD"` | `"BACKWARD"` | `"LEFT"` | `"RIGHT"` | `"STOP"`)
  * `UPDATE_LIST` / `SYNC_LIST` (`list`: string array up to 50 names, `index`: int)

---

## Required Libraries & Setup

### ESP-MAIN
* **Board:** ESP32 Dev Module / DOIT ESP32 DevKit V1
* **Libraries:** `HX711` (bogde), `Preferences` (built-in)

### ESP-AUX
* **Core:** Arduino ESP32 Core `2.0.17` recommended
* **Libraries:** `TFT_eSPI`, `Adafruit TouchScreen`, `PNGdec`, `AsyncTCP`, `ESPAsyncWebServer`, `ArduinoJson` (v6), `LittleFS` / `SD` / `Preferences` (built-in)

### Flashing & Pairing Steps
1. **Flash `ESP-AUX`** and upload the LittleFS `data/` folder containing `/index.html`, `/LeagueGothic-Regular.woff2`, and `/Poppins-SemiBold.woff2`.
2. **Optional SD Card:** Format as FAT32 and place `/NSBM_TFT.png` or `/NSBM_logo.png` in the root directory for the boot splash logo. Telemetry logs automatically to `/usher_log_nb.csv` every 5 seconds.
3. **Read MAC Addresses:** Open Serial Monitor (`115200` baud) on both boards at boot.
   * Paste `ESP-AUX` MAC into `espAuxMacAddress[]` in `ESP-MAIN`.
   * Paste `ESP-MAIN` MAC into `mainBoardMAC[]` in `ESP-AUX`.
4. **Hardware E-Stop:** Once your NC E-Stop switch is wired between `GPIO 4` and `GND` on `ESP-MAIN`, change `#define ENABLE_SOFTWARE_ESTOP false` to `true`.
5. **Touch Calibration:** On first boot (or by tapping the screen during the 6-second boot splash / pressing `RECAL` on the `LOG` page), follow the 4 yellow corner targets. Calibration is saved to flash via `Preferences`.

---

## Load Cell Calibration (`ESP-MAIN`)

Ensure the award tray is **empty** at power-on (auto-tare runs non-blocking at boot). Open the Serial Monitor at **`115200` baud** with **Newline** line ending:

| Command | Action |
| :--- | :--- |
| `tare` | Zero the scale now (tray empty). |
| `cal 500` | Place a known `500 g` mass on the tray and send this command. The calibration factor is saved to flash. |
| `raw` | Print raw HX711 counts, smoothed average, offset, and scale factor. |

---

## Repository Structure (Suggested)

```text
UsherBot_v3/
├── ESP-MAIN/
│   └── ESP-MAIN.ino
├── ESP-AUX/
│   ├── ESP-AUX.ino
│   └── data/
│       ├── index.html
│       ├── LeagueGothic-Regular.woff2
│       └── Poppins-SemiBold.woff2
├── SD_Card_Assets/
│   └── NSBM_TFT.png
└── README.md
```

---

## Roadmap
* [ ] Re-integrate **ESP-CAM** vision module
* [ ] Restore battery voltage/percentage monitoring
* [ ] Stage marker detection (`ST_MARKER`) integration
