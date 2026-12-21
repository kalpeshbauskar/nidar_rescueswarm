# Phase-1 PX4 Parameters To Set On The Real Aircraft

Do **not** treat simulated values for the parameters below as final flight values. Configure and verify them on the actual Pixhawk 6C airframe (bench setup, first hover log, and autotune).

## 1. Frame, Actuators & Motor Geometry (Bench Setup — Props OFF)
- `SYS_AUTOSTART` — select generic 650/quadrotor X airframe (e.g., `4001` Generic Quadrotor X), then configure actuator geometry in QGC.
- `CA_AIRFRAME` = `0` (Multirotor)
- `CA_ROTOR_COUNT` = `4`
- `CA_ROTOR0_PX/PY`, `CA_ROTOR1_PX/PY`, `CA_ROTOR2_PX/PY`, `CA_ROTOR3_PX/PY` — measure exact motor-shaft coordinates relative to aircraft CG on the built 980 mm wheelbase frame (nominal `±0.3465 m` FRD diagonal).
- `CA_ROTOR0..3_KM` — set CW/CCW yaw-torque signs matching actual motor spin direction and mounted prop blades (verify props-off spin direction and motor order in QGC Actuators tab).
- `PWM_MAIN_FUNC1..4` (or DShot/OneShot config matching Hobbywing X6-SE integrated FOC ESCs — check Hobbywing X6-SE signal protocol and PWM min/max calibration).
- `MOT_ORDERING` / motor spin test — confirm all 4 motors respond to correct corner and spin in the right direction before fitting props.

## 2. Telemetry & Companion Link (Pixhawk 6C Hardware-Only Params)
*(Absent from SITL `simulation/px4-runtime/etc/extras/parameters.json.xz`, verified to exist in PX4 hardware firmware source.)*
- `MAV_0_CONFIG` = `101` (assign MAVLink instance 0 to **TELEM1**, connected to SIYI HM30 air unit UART).
- `SER_TEL1_BAUD` — **TODO**: set to match the exact baud rate configured on the SIYI HM30 air unit (check SIYI FPV app / HM30 config; commonly `57600` or `115200`).
- `UXRCE_DDS_CFG` = `0` (explicitly disable uXRCE-DDS client — no Jetson companion computer is fitted in Phase 1).

## 3. RC, Calibration & Power Module (Bench Setup)
- `RC_MAP_*` and RC calibration via QGC with SIYI HM30 ground/air unit S.BUS link.
- Confirm RC loss behavior on bench (props off!): turn off HM30 transmitter and confirm PX4 detects RC loss within `COM_RC_LOSS_T` (1.0 s) and commands `NAV_RCL_ACT` = `2` (RTL).
- Sensor calibrations on the assembled aircraft: accelerometer, gyroscope, level horizon, compass (outdoors away from steel/power lines).
- `BAT1_A_PER_V`, `BAT1_V_DIV` (power module voltage/current calibration) — verify reported pack voltage against a calibrated multimeter and current against a watt-meter/clamp meter.
- `BAT1_R_INTERNAL` — measure 6S Tattu 22,000 mAh pack internal resistance (or leave `-1.0` auto-estimate after checking sag in first hover log).
- `EKF2_MAG_TYPE` / compass offset / `CAL_MAG0_ROT` — verify external M9N GNSS/compass mast orientation matches actual mounting arrow.

## 4. Hover Throttle (Set From First Hover Log)
- `MPC_THR_HOVER` — **do NOT use the SITL estimate (`0.4403`) or bench-curve interpolation (`52.36%`) as final.**
  - Start with a safe hover value (`0.50` default or conservative initial guess) in Stabilized/Position mode with a safety pilot on sticks.
  - Read steady hover throttle from the ULog (`vehicle_thrust_setpoint` / `actuator_motors`), update `MPC_THR_HOVER`, and verify neutral-stick altitude hold.
- `MPC_THR_MIN` / `MPC_THR_MAX` — confirm healthy reserve above hover throttle.

## 5. Rate & Attitude PID Gains (Tune On Real Aircraft)
- `MC_ROLLRATE_P`, `MC_ROLLRATE_I`, `MC_ROLLRATE_D`, `MC_ROLLRATE_K`
- `MC_PITCHRATE_P`, `MC_PITCHRATE_I`, `MC_PITCHRATE_D`, `MC_PITCHRATE_K`
- `MC_YAWRATE_P`, `MC_YAWRATE_I`, `MC_YAWRATE_D`
- `MC_ROLL_P`, `MC_PITCH_P`, `MC_YAW_P`
- `IMU_GYRO_CUTOFF`, `IMU_DGYRO_CUTOFF`, notch filter frequencies (from first hover FFT vibration log on 22×7.0 folding props!)
- Recommended flow:
  1. First hover on conservative low-vibration defaults (check motor/ESC heat and IMU FFT).
  2. Run PX4 MC Autotune (`MC_AT_START`) in calm wind once hover is stable, inspect resulting gains before saving.
  3. Re-check step response and thermal margin after any airframe mass change (e.g., before moving to Phase 2).
