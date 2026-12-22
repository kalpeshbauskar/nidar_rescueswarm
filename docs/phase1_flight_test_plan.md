# NIDAR RescueSwarm — Phase 1 Flight Test Plan

**Scope:** Single-aircraft baseline bring-up and PX4 Mission-mode validation **without** companion computer (Jetson Orin Nano), camera (IMX477), LiDAR (TFmini Plus), RTK (ZED-F9P), drop rack, servos, or packages.  
**Hardware:** Pixhawk 6C (PX4, same version as `simulation/imported/PX4-Autopilot`), 4× Hobbywing X6-SE 280KV + 22×7.0 props, 980 mm wheelbase Z25 folding quad, Tattu 22,000 mAh 6S 25C LiPo, SIYI HM30 (S.BUS RC + TELEM1 MAVLink to QGroundControl), standard M9N GNSS/compass from Pixhawk kit.  
**Parameter baseline:** `px4_params/phase1_safe.params` + real-aircraft items in `px4_params/phase1_TODO_on_aircraft.md`.

> **Safety Rule:** Any single failed **Go/No-Go** gate stops progression to the next stage. Fix the root cause, log the change, and re-run the failed gate before advancing.

---

## Stage 0 — Pre-Flight Build & Mass Measurement
1. Weigh the completed Phase-1 airframe **without** battery and **with** Tattu 22,000 mAh 6S LiPo on a calibrated scale.
2. Replace every `NEEDS_PHYSICAL_MEASUREMENT` placeholder in `simulation/hardware/config.py` (especially `siyi_hm30_antennas_and_cables` and `printed_parts`).
3. Measure CG offset along X/Y axes (verify CG is centered within ±10 mm of geometric thrust center).
4. Inspect Z25 folding arm locks, motor mount bolts, CF tubes for delamination, landing gear struts, and XT90-S solder joints.
5. Check all 6 LiPo cell voltages (4.18–4.20 V/cell balanced; reject pack if cell delta > 0.03 V).

**Data to record:** measured dry mass, measured AUW, measured CG offset, battery serial ID, individual cell voltages, ambient temp & wind.

**Go/No-Go:**
- Physical AUW verified and T/W ≥ 2.5:1 (expected ~3.6:1 at ~6.6 kg estimate).
- All mechanical fasteners torqued & threadlocked; folding joints lock with zero play.
- Zero loose wiring near prop arcs; antennas firmly mounted and clear of carbon shielding.

---

## Stage 1 — Bench Checks (PROPS OFF)
1. **Firmware & Parameters:** Flash matching PX4 firmware on Pixhawk 6C.
   - **Select the airframe in QGC first** (changing the airframe resets parameters to airframe defaults!), **then** load `px4_params/phase1_safe.params` **after** airframe selection.
   - Set/confirm hardware-only params (also listed in `phase1_TODO_on_aircraft.md`):
     - `MAV_0_CONFIG = 101` (TELEM1)
     - `SER_TEL1_BAUD` matching SIYI HM30 air-unit UART config (verify QGC connects reliably over HM30 link)
     - `UXRCE_DDS_CFG = 0` (disabled — no Jetson)
   - **Reboot** the Pixhawk 6C, then **re-read all parameters from the vehicle and diff them against `px4_params/phase1_safe.params`** to confirm every parameter persisted (especially `BAT*`, `COM_RC*`, `NAV_*`, `GF_*`, `MPC_*`, `COM_FAIL_ACT_T`, `UXRCE_DDS_CFG`, `SER_TEL1_BAUD`).
2. **Power & Sensor Calibration:**
   - Verify Pixhawk power module voltage against calibrated multimeter (±0.1 V) and check current reading at idle.
   - Calibrate accelerometer, gyroscope, level horizon, and compass (outdoors, ≥10 m from cars/steel/power lines).
   - Verify M9N GNSS lock outdoors: ≥10 satellites, HDOP < 1.5, stable home position.
3. **RC Link & Failsafes (PROPS OFF):**
   - Calibrate SIYI HM30 S.BUS channels in QGC; verify correct roll/pitch/yaw/throttle signs and flight-mode switch (Manual/Stabilized, Position, Mission, RTL).
   - Verify safety kill switch immediately cuts motor output.
   - **RC Loss test:** Switch off HM30 transmitter; confirm QGC/PX4 announces RC loss within `COM_RC_LOSS_T` (1.0 s) and triggers `NAV_RCL_ACT = 2` (RTL). Re-enable TX and verify recovery.
   - **GCS Data-Link Loss test:** Disconnect QGC MAVLink stream; confirm PX4 triggers `NAV_DLL_ACT = 2` (RTL) after `COM_DL_LOSS_T` (10 s).
   - **Battery Failsafe test:** Temporarily verify low/critical/emergency warning logic in QGC (`BAT_LOW_THR = 0.30`, `BAT_CRIT_THR = 0.25`, `BAT_EMERGEN_THR = 0.20`, `COM_LOW_BAT_ACT = 3`). Restore thresholds and double-check saved values.
4. **Actuators & Motor Direction (PROPS OFF):**
   - Confirm motor order (1–4) matches QGC/PX4 quadrotor X layout.
   - Confirm spin direction of each Hobbywing X6-SE motor matches CW/CCW blade assignment with stickers/ribbons on motor shafts.
   - Confirm Hobbywing X6-SE ESCs arm cleanly with zero desync or abnormal beeps.
5. **Mission Upload Check:**
   - Generate small-field plan: `python3 tools/export_qgc_plan.py --drone 1 --home-lat <LAT> --home-lon <LON> --alt 25 --speed 5 --scale 0.15 --out field_s015.plan`.
   - Upload over SIYI HM30 TELEM1 from QGC, download it back, and verify waypoint count, altitudes, speed, RTL item, and geofence polygon.

**Data to record:** QGC parameter backup (`.params`), HM30 baud/RSSI/packet-loss at 20 m, multimeter vs telemetry voltage, satellite count & HDOP, motor spin sign verification checklist, kill-switch test pass.

**Go/No-Go:**
- Zero pre-arm errors outdoors with GNSS lock.
- QGC telemetry continuous over HM30 TELEM1 (0% sustained packet loss on bench).
- All 4 motor positions & spin directions 100% verified.
- RC loss, GCS loss, and kill switch behave as specified.

---

## Stage 2 — First Hover (Low Altitude, 2–3 m AGL)
*Crew:* Safety pilot (hands on HM30 sticks), GCS operator (calling altitude/voltage/warnings), spotter (perimeter).  
*Conditions:* Open flat field, ≥50 m clear radius, wind < 3 m/s, zero bystanders inside perimeter.  
*Pre-step:* Fit balanced 22×7.0 folding props; verify torque and blade unfold freedom. Double-check `MPC_THR_HOVER` starts conservative (`0.50` default, not the SITL estimate).

1. Arm in Stabilized mode at idle; verify smooth spin-up, no frame shake, no unusual sound. Disarm.
2. Take off smoothly to **2.0 m AGL** and hover for 30–60 s in Stabilized mode, checking trim drift and yaw stability.
3. Land gently and immediately check motor/ESC/battery/connector temperatures by hand (warm OK; too hot to hold = stop).
4. Second hover (2–3 min) at **3.0 m AGL**: switch briefly to Altitude Hold, then Position Hold; verify rock-solid lock with zero toilet-bowling (compass check).

**Data to record:**
- PX4 `.ulg` flight log (full high-rate IMU/actuator logging).
- Vibration metrics (`sensor_accel` RMS / clipping count, FFT spectral peaks for 22×7.0 props).
- Measured steady **hover throttle** (`vehicle_thrust_setpoint` / `actuator_motors`).
- Measured **hover current (A) and power (W)**, total **mAh consumed per minute** (`battery_status`).
- Post-flight pack resting voltage per cell and component temperatures (motors, ESCs, XT90-S, PDB, HM30).
- Horizontal/vertical position hold drift (standard M9N GNSS accuracy).

**Go/No-Go:**
- No uncontrolled oscillations, yaw drift, or toilet-bowling in Position mode.
- Vibration clipping = 0; accel vibration within PX4 healthy limits (≤30 m/s² peak, ideally <15 m/s² RMS).
- Motor/ESC/battery/XT90-S temperatures ≤55 °C (comfortable to touch).
- Update `MPC_THR_HOVER` from the ULog before Stage 3.
- Compute real hover endurance from measured current/min and compare against Task A estimate (`43.16 min` at 80% usable).

---

## Stage 3 — Manual Flight Envelope Expansion
1. Hover at 5–10 m AGL in Position mode. Execute gentle roll/pitch/yaw step inputs (small stick deflections, verify crisp damping and zero overshoot).
2. Fly slow box pattern (±20 m N/S/E/W) at **3–5 m/s** and 10–15 m AGL.
3. Test manual climb/descent at `MPC_Z_VEL_MAX_UP` (2.0 m/s) and `MPC_Z_VEL_MAX_DN` (1.5 m/s); verify no wobble during descent.
4. Test **manual RTL switch** from 30 m out: verify climb to `RTL_RETURN_ALT` (30 m), straight transit, descent, touchdown, and auto-disarm (`COM_DISARM_LAND = 2.0 s`).
5. Optionally run PX4 MC Autotune (`MC_AT_START`) in calm wind (<2 m/s); review gains and re-hover to verify.
6. Confirm usable **HM30 RC + MAVLink telemetry link quality** at ≥150 m horizontal range.

**Data to record:** `.ulg` log, vibration/notch FFT check, step-response overshoot/settling time, max current draw during climb/acceleration, current per minute in cruise, HM30 RSSI/latency/packet loss vs range, GNSS horizontal accuracy (`eph`/`epv`).

**Go/No-Go:**
- Crisp, damped attitude & position tracking with zero oscillations.
- Manual RTL lands accurately within ~3 m of home (limited by standard M9N GNSS) and auto-disarms cleanly.
- Measured cruise power/min supports ≥2× the planned mission duration within 80% usable battery capacity.
- Zero HM30 link drops over full planned operating radius.

---

## Stage 4 — Small-Scale Autonomous Mission (`--scale 0.15`)
1. Export plan at actual test-field home GPS:
   ```bash
   python3 tools/export_qgc_plan.py --drone 1 --home-lat <LAT> --home-lon <LON> \
     --alt 25 --speed 5 --scale 0.15 --out phase1_field_s015.plan
   ```
2. Temporarily lower `GF_MAX_HOR_DIST` to **60.0 m** for the small-field test.
3. Upload `.plan` (mission + inclusion geofence) via QGC over HM30 TELEM1.
4. Pre-arm check: battery ≥ 95%, M9N GNSS `eph < 1.5 m`, wind < 5 m/s, safety pilot ready on Position/Stabilized override switch.
5. Start Mission mode from QGC. Monitor progress on QGC map; **do not touch sticks** unless intervention is required.
6. Verify complete sequence: `TAKEOFF` (25 m) → `DO_CHANGE_SPEED` (5 m/s) → all 10 lawnmower waypoints → `RTL` → land & auto-disarm.
7. Optional controlled failsafe spot-checks at safe altitude (safety pilot ready):
   - Switch-triggered RTL from mid-pattern.
   - Deliberate GCS disconnect test (confirm RTL after 10 s).

**Data to record:** `.ulg` log, QGC telemetry log (`.tlog`), cross-track error along lanes, mission duration vs exporter estimate (`99.2 s` est.), mAh consumed & current/min, landing error vs takeoff spot, `eph`/`epv` stats, HM30 link quality.

**Go/No-Go:**
- All 10 waypoints completed cleanly with no mode dropouts or geofence nuisance triggers.
- Cross-track error < 3 m and altitude tracking within ±1.5 m.
- Actual flight time & battery consumption match budget with ≥30% pack remaining at landing.
- Zero vibration/ESC/EKF warnings in the `.ulg`.

---

## Stage 5 — Full-Scale Autonomous Mission (`--scale 1.0`)
1. Inspect field clearances for the full ~160 m × 288 m zone (+20 m geofence margin = ~200 m × 328 m).
2. Restore `GF_MAX_HOR_DIST = 240.0 m` (matching `px4_params/phase1_safe.params`; full-scale max WP distance is `203.65 m`, giving `36.35 m` margin ≥ `30 m`).
3. Export full-scale plan at actual field home GPS:
   ```bash
   python3 tools/export_qgc_plan.py --drone 1 --home-lat <LAT> --home-lon <LON> \
     --alt 25 --speed 5 --scale 1.0 --out phase1_field_s100.plan
   ```
   *(Confirm exporter reports ≤60% of **measured** endurance, not just the `43.16 min` Phase-1 estimate!)*
4. Upload plan + geofence, confirm battery ≥ 98%, verify wind < 5 m/s, fly full mission with safety pilot maintaining visual line of sight (VLOS) throughout.
5. Repeat once for **Drone 2** (`--drone 2`) after Drone 2 completes Stages 0–4 independently.

**Data to record:** `.ulg` + `.tlog`, full-mission duration vs estimate (`7.08 min` est.), total Wh and mAh consumed (and average mAh/min), peak current & minimum loaded pack voltage, motor/ESC/battery temperatures, vibration FFT summary, GNSS `eph`/`epv` and RTL landing error (m), HM30 RSSI/packet-loss at farthest corner (~205 m).

**Go/No-Go (Phase 1 Sign-Off → Ready for Phase 2 Integration):**
- Full-scale `--scale 1.0` mission completes autonomously, lands safely at home, and auto-disarms.
- Minimum loaded pack voltage stays above `BAT_CRIT_THR` / 3.50 V/cell floor and consumes ≤60% usable capacity (measured).
- Vibration, thermal, EKF2, and telemetry link margins all green with zero warnings.
- Updated measured mass, hover throttle, PID gains, and endurance numbers written back into `simulation/hardware/config.py` and `docs/hardware_assumptions.md`.
