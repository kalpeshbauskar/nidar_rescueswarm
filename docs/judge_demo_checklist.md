# NIDAR RescueSwarm - Judge Demo Checklist

*Updated against [`Final Ordered BOM.xlsx`](../Final%20Ordered%20BOM.xlsx) (`simulation/hardware/config.py`, `simulation/dual/dual_rescue.sdf`).*

**PRE-FLIGHT & HARDWARE CONFIGURATION VALIDATIONS (`tests/test_hardware_integration.py` + `validate.py`)**
- [x] Verify exact package allocation: 2 drones, 5+5 distribution (`10 × 0.200 kg = 2.000 kg` payload).
- [x] Verify reconciled AUW (`simulation/hardware/config.py`): **8.148 kg / drone** loaded (**7.148 kg** dry), **16.297 kg** fleet total (≤ 25.0 kg limit). *(Raw Excel sheet sum w/ 987 g PETG spool: 8.810 kg / drone, 17.620 kg fleet.)*
- [x] Verify propulsion & battery limits: Hobbywing X6-SE 280KV + 22×7.0 (2270) props (`24.0 kgf` peak/drone, **2.95:1 T/W** loaded) + Tattu 22,000 mAh 6S 25C LiPo (`488.4 Wh` nominal, `390.72 Wh` usable, `97.68 Wh` 20% reserve).
- [x] Verify airframe & sensor geometry in SDF (`dual_rescue.sdf`): 980 mm wheelbase (22" props, 134 mm tip clearance), 780 mm landing track, Arducam IMX477 (63° HFOV), Benewake TFmini Plus LiDAR (`0.1–12 m`), GenX ZED-F9P RTK GNSS.
- [x] Verify offline private mesh & failsafe state machine (`test_11`–`test_14` in `tests/test_hardware_integration.py`).

**SIMULATION / SITL FLIGHT VALIDATIONS**
- [x] Automated 16/16 hardware/SDF unit checks pass on `Final Ordered BOM.xlsx` (`pytest tests/test_hardware_integration.py`).
- [x] Full 2-drone Gazebo + PX4 SITL mission (`./run_latest_bom.sh`, `WIND_SPEED=0.0`, `DETECTOR=ssd`) passed at **8.148 kg** AUW + TFmini Plus LiDAR (`simulation/dual/results_20261216_232118/`: **10/10 detections**, **10/10 verified deliveries**, `0.30–1.10 m` radial error, `896.0 s` / `~14.9 min`, `9.02 m` min separation, `69.35% / 64.14%` final SOC, `validate.py` PASS).
- [x] QGroundControl + RViz2 + Gazebo stack launched simultaneously during `results_20261216_232118` SITL validation.
- [x] Full 2-drone Gazebo + PX4 SITL mission (`./run_latest_bom.sh`, `WIND_SPEED=5.0`, `DETECTOR=ssd`) passed `validate.py` (`15/15` hardware checks PASS) at **8.148 kg** AUW (`simulation/dual/results_wind5_20261216_234840/`: **10/10 detections**, **10/10 drops**, **8/10 within 2.5 m verified radius** [`0.31–1.98 m`]; 2 early Drone 1 canisters drifted [`3.68 m`, `7.11 m`] under 5.0 m/s North wind; `1679.7 s / 1555.0 s`, `7.56 m` min separation, `31.43% / 36.78%` final SOC with `97.68 Wh` 20% reserve intact).
- [ ] Verify physical hardware bench & flight tests (motor/ESC thermals, real LiPo voltage sag, MG90S release friction, RTK fix & IMX477 field detection).
