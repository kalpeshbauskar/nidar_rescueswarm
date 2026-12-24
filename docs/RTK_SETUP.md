# NIDAR RTK Setup Guide (Beginner's Checklist)

This guide explains how to set up offline **RTK (centimetre-level GPS)** for the two NIDAR drones using a **u-blox ZED-F9P** base station connected to the ground station laptop over USB. **No internet is required.**

---

## 1. Parts to Buy or Check
- **Ground Base Station (1x):**
  - u-blox **ZED-F9P** USB RTK base module (e.g., Ardusimple simpleRTK2B Basic/Lite or Holybro H-RTK F9P Base).
  - **Multi-band GNSS antenna** (L1/L2, e.g., helical or survey patch) with SMA cable.
  - **10 cm+ metal ground plane** (if using a patch antenna) and a **tripod** or level stand.
  - Good-quality **USB data cable** (not charge-only) to the laptop.
- **On Each Drone (2x):**
  - **F9P Rover GPS** (e.g., Holybro H-RTK F9P Helical / Rover) connected to the Pixhawk 6C **`GPS1`** port.
  - Telemetry radio link to the laptop:
    - Drone 1: **SIYI HM30** ground unit on USB (`/dev/ttyUSB0` or `/dev/ttyACM0`, `57600` or `115200` baud).
    - Drone 2: telemetry radio or second link.

---

## 2. Wiring & Pixhawk Parameters
1. **Base:** Screw the L1/L2 antenna onto the ZED-F9P base board, place the antenna on the tripod in clear sky, and plug the USB cable into the laptop.
2. **Drones:** Connect the F9P rover module to **`GPS1`** on Pixhawk 6C (`TX -> RX`, `RX -> TX`, `5V -> 5V`, `GND -> GND`).
3. **Pixhawk 6C parameters (ArduCopter 4.4.4):**
   - `GPS_TYPE = 1` (AUTO) or `2` (uBlox)
   - `SERIAL3_PROTOCOL = 5` (GPS), `SERIAL3_BAUD = 115` (115200)
   - `GPS_AUTO_CONFIG = 1`
   - Keep `EK3_SRC1_POSXY = 3` (GPS).

---

## 3. First Test Outdoors (Step-by-Step)
1. **Clear sky:** Place the base tripod **at least 5 m away from buildings and trees**, and do **not** move the tripod after starting Survey-In.
2. **Connect drones:** Open `CONNECT` in NIDAR GCS, select each drone's port and baud (`115200` or `57600` for HM30), and click `CONNECT`.
3. **Connect RTK Base:** In the `RTK BASE (ZED-F9P USB)` panel at the bottom of `CONNECT`:
   - Select the base port (e.g. `/dev/ttyACM0`) and baud (`115200`).
   - Leave mode on **`SURVEY-IN`**, `60 s`, `2.0 m` (or enter known `FIXED` coordinates if reusing a surveyed mark).
   - Click **`CONNECT BASE`**. The GCS automatically configures RTCM `1005, 1074, 1084, 1094, 1124` (every `1 s`) and `1230` (every `10 s`), verifies every CRC-24Q checksum, and forwards corrections to both drones.
4. **Wait 1–2 minutes:**
   - Header changes from `RTK: SURVEY` (amber) → **`RTK: READY (<bytes>/s)`** (green).
   - On `CONNECT`, watch both drones move from `3D FIX` → **`RTK FLOAT`** → **`RTK FIXED`** (typical accuracy `0.01–0.03 m`, `>= 12` satellites).
5. **Pre-flight `CHECK`:**
   - Verify **`RTK corrections`** is **GREEN** for both drones.
   - *(If flying without RTK: leave the base disconnected (`NO BASE`, never an error) and tick **`NO RTK BASE — accept flying WITHOUT RTK`** on `CHECK` before pressing `START`.)*
6. **If the base USB cable is unplugged mid-flight:**
   - Header shows **`RTK: CORRECTIONS LOST`**, drones keep flying safely (`3D FIX`), and the GCS automatically reconnects if plugged back in.
