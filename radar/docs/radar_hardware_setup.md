# HLK-LD2451 Hardware Setup & UART Interface Guide

> **Verification Status:** **HARDWARE-UNVERIFIED.** Protocol constants and electrical ratings below are taken from the official Hi-Link `HLK-LD2451使用手册_V1.03` (`2024-08-21`) and `LD2451串口通信协议 V1.03` (`2024-07-01`). Live bench testing with a physical HLK-LD2451 module is still required.

---

## 1. Electrical & Mechanical Specifications (V1.03 User Manual)

- **Operating Frequency:** 24.00 GHz – 24.25 GHz (FMCW, ISM band, FCC/CE/SRRC)
- **Max EIRP:** 20 dBm
- **Sweep Bandwidth:** `< 200 MHz` (exact active bandwidth $B$ and chirp slope $S$ are **NOT DOCUMENTED**)
- **Supply Voltage:** DC 5 V (`> 200 mA` capability; average operating current `107 mA`)
- **IO Logic Level:** **3.3 V TTL** (do NOT connect 5 V UART TX directly to module `RX` without level shifting)
- **Operating Temperature:** -40 °C to +85 °C
- **Module Dimensions:** 70 mm × 35 mm, 2.54 mm pin header

---

## 2. Pinout & USB-UART Wiring (6-Pin Header)

| Pin | Symbol | Name | Function / Wiring |
| :--- | :--- | :--- | :--- |
| 1 | `VIN` | Power Input | Connect to regulated **5 V DC** (`> 200 mA`) |
| 2 | `GND` | Ground | Connect to common power & USB-UART `GND` |
| 3 | `OT1` | GPIO1 | Approach indicator (`HIGH` = approaching target, `LOW` = clear; toggles 3× on boot) |
| 4 | `TX` | UART TX (3.3 V) | Connect to USB-TTL adapter **RX** |
| 5 | `RX` | UART RX (3.3 V) | Connect to USB-TTL adapter **TX** (3.3 V logic) |
| 6 | `OT2` | GPIO2 | Reserved / currently undefined in V1.03 manual |

---

## 3. UART Serial Parameters

- **Baud Rate:** `115200 bps` (default)
- **Data Bits:** `8`
- **Parity:** `None`
- **Stop Bits:** `1` (`8N1`)
- **Byte Order:** Little-endian
- **Output Cadence:** `~100 ms` (10 Hz) when targets are detected; `~1 s` (1 Hz) when no targets are detected.

---

## 4. Heavy-Vehicle Mounting Guidelines (Manual Section 5.5)

1. Keep the front antenna face unobstructed; any protective radome/enclosure must be 24 GHz RF-transparent (no metal, carbon fiber, or conductive paint).
2. Mount rigidly to avoid chassis vibration, which corrupts Doppler velocity estimates.
3. Prevent rear-lobe false detections from behind the radar using a metallic rear backing/shield plate if rear chassis components or cargo move behind the module.
4. Set `sensor_mount` coordinates `(x_m, y_m, yaw_deg)` and `mounted_side` in [config/radar_zones.yaml](file:///f:/mm%20Wave%20radar/radar-software/config/radar_zones.yaml) to match physical installation.

---

## 5. Bench-Test Checklist Before Field Use

1. Confirm 5 V supply stability (`> 200 mA`) and 3.3 V UART adapter voltage level.
2. Connect via `py -3.13 main.py --mode hardware --port COMx --baudrate 115200 --steps 20`.
3. Verify raw hex frames (`F4 F3 F2 F1 ... F8 F7 F6 F5`), empty frames (`00 00`), angle sign polarity (`angle_sign: 1` vs `-1`), and direction polarity (`0x01` approaching vs `0x00` receding) against a known walking/driving test target.
4. Once verified on physical hardware, set `serial.hardware_protocol_verified: true` in [config/settings.yaml](file:///f:/mm%20Wave%20radar/radar-software/config/settings.yaml).

