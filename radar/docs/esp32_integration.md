# ESP32 + HLK-LD2451 Integration Guide

> **Verification Status:** **HARDWARE-UNVERIFIED.** Firmware compiles against standard Arduino-ESP32 / PlatformIO APIs and mirrors the verified Python V1.03 protocol/processing pipeline, but live execution on physical ESP32 + HLK-LD2451 hardware has not yet been bench-tested.

---

## 1. Wiring & Electrical Factors

### 1.1 Logic Levels & Pin Mapping

The **HLK-LD2451** operates on a **5 V DC** supply (`> 200 mA`, `107 mA` avg) and uses **3.3 V TTL** UART/GPIO signals—matching the ESP32 `3.3 V` GPIO voltage natively without a logic-level shifter.

| HLK-LD2451 Pin | Classic ESP32 (`esp32dev`) | ESP32-S3 | ESP32-C3 | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `1: VIN (5 V)` | External 5 V rail (`> 500 mA`) | External 5 V rail | External 5 V rail | **Do NOT power from ESP32 3.3 V pin** |
| `2: GND` | `GND` | `GND` | `GND` | Mandatory common ground |
| `3: OT1 (GPIO1)` | `GPIO 4` | `GPIO 4` | `GPIO 4` | Hardware approach indicator (`HIGH` = approaching) |
| `4: TX (3.3 V)` | `GPIO 16 (RX2)` | `GPIO 18 (RX2)` | `GPIO 20 (RX1)` | Sensor TX → ESP32 RX |
| `5: RX (3.3 V)` | `GPIO 17 (TX2)` | `GPIO 17 (TX2)` | `GPIO 21 (TX1)` | Sensor RX → ESP32 TX |
| `6: OT2` | Unconnected | Unconnected | Unconnected | Undefined in V1.03 manual |

### 1.2 Indicator Outputs (Driver Assistance Only — No Vehicle Actuation)

| Output | Classic ESP32 Pin | Function |
| :--- | :--- | :--- |
| Status LED | `GPIO 2` | Blinks when UART stream is valid & fresh; off on fault/stale |
| Warning LED | `GPIO 25` | Active hazard warning (`LOW_ADVISORY`..`EMERGENCY`) |
| Fault / Stale LED | `GPIO 26` | Active on `STALE_DATA`, `INVALID_PACKET`, or `PARTIAL_FRAME` |
| Buzzer (PWM `LEDC`) | `GPIO 27` | Non-blocking patterns (`SINGLE_CHIME`, `INTERMITTENT_BEEP`, `FAST_PULSE`, `CONTINUOUS_EMERGENCY`, `FAULT_TONE`) — drive via NPN/MOSFET transistor if buzzer > 12 mA |

### 1.3 Heavy-Vehicle Power & Automotive EMI Factors

Heavy trucks/buses use **12 V or 24 V** electrical systems subject to alternator load dumps and inductive transients:
1. Use an automotive-rated isolated/protected **DC-DC buck converter** (input `9–36 V`, output regulated `5.0 V`, `>= 1 A`) with input TVS diode and reverse-polarity protection—never use a linear regulator from `24 V`.
2. Add local decoupling (`100 uF` electrolytic + `100 nF` ceramic) near HLK-LD2451 `VIN`/`GND` to prevent brownouts during RF bursts.
3. Keep UART wires short/twisted (`< 30 cm`) or shielded, and avoid ESP32 boot-strapping pins (`GPIO 0`, `GPIO 2`, `GPIO 12`, `GPIO 15`) on UART lines.

---

## 2. Firmware Architecture (`esp32/ld2451_blindspot_node/`)

| File | Responsibility |
| :--- | :--- |
| [config.h](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/config.h) | Board-aware pins, baudrates (`115200`), mounting pose, Alpha-Beta gains, TTC/risk/warning prototype thresholds, bridge mode |
| [ld2451_protocol.h](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/ld2451_protocol.h) & [ld2451_protocol.cpp](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/ld2451_protocol.cpp) | Stateful V1.03 binary synchronizer (`F4 F3 F2 F1 ... F8 F7 F6 F5`), partial-frame timeout, invalid-frame rejection, optional `FD FC FB FA` config commands |
| [blindspot_logic.h](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/blindspot_logic.h) & [blindspot_logic.cpp](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/blindspot_logic.cpp) | Validation, Alpha-Beta multi-target tracker (`MAX_TRACKS = 8`), 2D vehicle coordinate transform (or range-only fallback), validated TTC, `SAFE`–`CRITICAL` + `UNCERTAIN`, warning hysteresis |
| [alert_outputs.h](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/alert_outputs.h) & [alert_outputs.cpp](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/alert_outputs.cpp) | Non-blocking `millis()` LED & `LEDC` PWM buzzer controller (compatible with Arduino-ESP32 v2.x and v3.x) |
| [ld2451_blindspot_node.ino](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/ld2451_blindspot_node.ino) | Hardware Task Watchdog (`esp_task_wdt`), UART RX loop (`1024 B` RX buffer), `OT1` GPIO cross-check, stale stream guard, USB bridge output |
| [platformio.ini](file:///f:/mm%20Wave%20radar/radar-software/esp32/ld2451_blindspot_node/platformio.ini) | PlatformIO build targets for `esp32dev` and `esp32-s3-devkitc-1` |

---

## 3. Two USB Host Bridge Modes

Select via `ESP32_OUTPUT_MODE` in `config.h`:

1. **`ESP32_OUTPUT_MODE_JSON` (default):**
   - ESP32 runs tracking, zone detection, risk, warning, LEDs, and buzzer locally on-chip, and streams JSON lines over USB Serial (`115200 8N1`).
   - Python host reads it via [esp32_bridge.py](file:///f:/mm%20Wave%20radar/radar-software/radar/esp32_bridge.py) (`ESP32JsonBridgeDriver`).
2. **`ESP32_OUTPUT_MODE_BINARY`:**
   - ESP32 forwards raw HLK-LD2451 UART frames (`F4 F3 F2 F1 ... F8 F7 F6 F5`) over USB Serial while still driving local LEDs/buzzer.
   - Python host reads it unchanged via `HLKLD2451SerialDriver` (`py -3.13 main.py --mode hardware --port COMx`).

---

## 4. Building & Flashing

**PlatformIO:**
```powershell
cd "f:\mm Wave radar\radar-software\esp32\ld2451_blindspot_node"
pio run -e esp32dev -t upload
pio device monitor -b 115200
```

**Arduino IDE:**
1. Open `esp32/ld2451_blindspot_node/ld2451_blindspot_node.ino`.
2. Select your ESP32 board (`ESP32 Dev Module` / `ESP32S3 Dev Module`) and COM port.
3. Click **Upload** and open Serial Monitor at `115200 baud`.
