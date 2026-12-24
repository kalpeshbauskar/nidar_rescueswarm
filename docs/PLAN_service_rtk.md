# Plan: `service-rtk` (CONNECT, Launch Position from Drone GPS, RTK, SERVICE Page)

> Status: Saved for after `kit-sharing` is tested and committed. Do **not** start until explicitly approved.
> Branch to create after `kit-sharing`: `git switch kit-sharing && git switch -c service-rtk`
> Target: ArduCopter 4.4.4, two drones, one shared connection per drone (`gcs/drone_hub.py`). Never open a second connection.

## Global Rules for the Whole Page
- Locked while **either** drone is armed, and from `START MISSION` until both have landed (except `DISARM` stays available; refuse force-disarm above 1 m).
- User picks **one** drone at a time; its name is shown in large text and in every confirmation dialog.
- Show a result only when the drone reports it. No reply = `NO REPLY`, never `OK`.
- Every parameter write is read back and compared. Every action is logged to `SessionLogger`.
- Use only commands that exist in ArduCopter 4.4.4; flag anything uncertain.
- Work in 3 stages, stopping after each stage for review.

---

## Stage 1 — Sections 0 (CONNECT) & 1 (Launch Position from Drone GPS)

### 0. Connecting Both Drones (new `gcs/connect_page.py`, first tab: `CONNECT`)
1. One row per drone: port dropdown, baud rate, `CONNECT` / `DISCONNECT`, link quality. Accept USB serial, radio serial, UDP, and TCP (`pyserial` + `pymavlink`). Keep all existing CLI options.
2. `FIND DRONES` button: scan serial ports, listen briefly for a `HEARTBEAT`, show what answered (sysid, firmware, autopilot type).
3. Recognise a drone strictly by its system ID (`SYSID_THISMAV` / `HEARTBEAT.get_srcSystem()`): `1` = Drone 1, `2` = Drone 2. Swapped cables still map each drone into the right slot.
4. Same ID on both drones, unknown ID, or non-ArduCopter firmware: show clear red message and block PLAN upload and `START`.
5. Auto-reconnect after lost cable/radio link without restarting the app and without losing loaded plans; losing one drone never disturbs the other.
6. Show per drone: system ID, firmware version (`AUTOPILOT_VERSION`), connected by (`USB` / `radio` / `simulator`), last message age, onboard computer (`comp 191`) present or not.
7. USB is for bench only: if a drone is connected via USB, `START` stays disabled for it.
8. Remember last ports used (under `~/.nidar_gcs/`), always re-verifying system ID on connect.
9. Real-drone `START MISSION` stays disabled (`Pilot launch only`).

### 1. Launch Position from Drones' GPS (`gcs/plan_page.py`, `gcs/check_page.py`, `gcs/logic.py`)
1. `USE DRONE GPS` button: read BOTH drones' GPS and fill both launch points (replace assumed D2 = D1 + 3 m east with D2's real measured position).
2. Accept only: fresh data (`< 2 s`), 3D fix or better, `>= 8` satellites, disarmed, not moving. Average `10 s` and show spread + fix type (`3D` / `RTK FLOAT` / `RTK FIXED`).
3. No fix (usual indoors): show `"NO GPS FIX - go outside"` and keep the old value. Never use `(0, 0)`.
4. Show both drones live on the map with distance between them; warn if `< 3 m`, outside area, or closer to fence than plan allows. Without RTK, state distance is approximate.
5. Manual click/typing stays available as backup.
6. After `Make Routes`, if either drone moves `> 2 m` from planned home, show `LAUNCH POSITION CHANGED` and turn `CHECK` red until routes are made and uploaded again.
7. Field boundary still comes from the organisers' KML file.

---

## Stage 2 — Section A (RTK)

### New `gcs/rtk.py` + header pill + `CHECK` item
1. Base: ZED-F9P on USB; selectable port and baud rate; works offline (no internet).
2. Position mode: `SURVEY-IN` (default `60 s` and `2.0 m`, adjustable) or `FIXED` (typed known position). Show progress and accuracy.
3. Configure base to output RTCM `1005, 1074, 1084, 1094, 1124` every `1 s` and `1230` every `10 s`.
4. Send corrections to BOTH drones via `SharedDroneHub` as `GPS_RTCM_DATA`: verify RTCM CRC-24Q checksum first (drop bad frames), split into `<= 180` byte parts with proper flags and 5-bit sequence number.
5. Base display: satellites, survey accuracy, age of last correction, bytes/s. Per-drone display: fix type, satellites, accuracy, time in `RTK FIXED`.
6. Continue during flight. If base is unplugged: keep flying, show `CORRECTIONS LOST`, reconnect automatically.
7. `CHECK` page: `"RTK corrections"` green only if base is ready and corrections `< 3 s` old. If no base, allow operator to accept flying without RTK **before** start.

---

## Stage 3 — Sections B–G (`gcs/service_page.py` + `gcs/service_logic.py`)

- **B. Sensors & Health (read-only):** plain-English pre-arm messages, GPS, compass, accelerometer, vibration, battery, rangefinder height, RC input bars, firmware version.
- **C. Calibration (disarmed only, guided):**
  - 6-position accelerometer (`MAV_CMD_PREFLIGHT_CALIBRATION` + `MAV_CMD_ACCELCAL_VEHICLE_POS` `42429` — verify exact ArduCopter 4.4.4 ack behavior).
  - Level (`p5=2`), compass (`MAV_CMD_DO_START/ACCEPT/CANCEL_MAG_CAL` `42424–42426`), gyro (`p1=1`), barometer (`p3=1`).
  - Battery voltage/current multimeter check: suggest parameter, confirm before write, read back.
  - Show drone's own pass/fail message and `"reboot needed"` when applicable.
  - Live RC calibration saving `RC*_MIN/MAX/TRIM` only after confirmation.
- **D. ARM & Tests:**
  - `ARM` (bench only): requires `"PROPELLERS ARE REMOVED"` tick + confirmation naming drone; never force-arm; never disable arming checks; block if peer is armed; show drone's refusal reason; auto-disarm after `30 s`.
  - `DISARM`: always available on page; refuse force-disarm above `1 m`. Live armed state, mode, motor outputs. **No takeoff button.**
  - Motor test (`MAV_CMD_DO_MOTOR_TEST` `209`): one motor at a time, `<= 10%` throttle, `<= 2 s`, per-drone prop-off tick expiring after `5 min`, always-visible `STOP` button.
  - Kit bay test (`MAV_CMD_DO_SET_SERVO` `183`): open/close one bay at a time.
  - Radio & flight mode test: live channel motion and selected mode.
  - Lidar test: live height/signal compared to operator-typed height.
  - Camera test: picture, fps, detector state per drone.
  - RC failsafe check: guide operator to turn off TX while disarmed and show whether drone reports failsafe.
  - One-page PASS / FAIL / NOT DONE test record export per drone.
- **E. Parameters:** read all (`PARAM_REQUEST_LIST`), search, edit one (confirm old/new + read-back check), save/load file. Compare against required values (`WPNAV_SPEED`, `WPNAV_ACCEL`, `BATT_CAPACITY`, `RTL_ALT`, `RTL_LOIT_TIME`, `FENCE_TYPE`, `FENCE_ACTION`, `FENCE_ALT_MAX`, `FENCE_ENABLE`). Reject PX4 parameter files. Never copy calibration values, `SYSID_THISMAV`, or `SERIAL*` settings between drones.
- **F. Logs:** list (`LOG_REQUEST_LIST`) and download (`LOG_REQUEST_DATA`) with progress. **No delete button.**
- **G. Failsafe View (read-only):** plain-English summary of low battery, lost radio, lost GCS, fence breach, and GPS trouble.

*Stays in Mission Planner:* firmware installation, first frame setup, ESC calibration.

## Planned Tests (Fake Drones + Fake F9P Stream, Video Enabled)
- Swapped ports still map to right drone; duplicate ID blocked; unplug/reconnect one drone while the other keeps working.
- Launch position rejects no fix, stale data, moving drone, and `(0,0)`; moving `> 2 m` after planning turns `CHECK` red.
- ARM refused without tick and when peer is armed; page locks when armed; `NO REPLY` never shown as `OK`; bad param read-back caught; motor test refused without tick / after `5 min`.
- RTCM fragment reassembly equals exact original bytes; bad CRC dropped; base unplug/reconnect; corrections reach both drones.
- Existing 4 pages and `ABORT` continue to work.
