# NIDAR RescueSwarm — Mission Planner Setup & Hardware Checklist

> **Firmware Notice (Important!):**  
> Your simulation stack ([simulation/dual/mission.py](file:///home/kalpeshbauskar/nidar_rescueswarm/simulation/dual/mission.py), `px4_import/PX4-Autopilot`, `px4_msgs`) runs **PX4 Autopilot**, whereas **Mission Planner** is built for **ArduPilot (ArduCopter)**.
> - If your real **Pixhawk Pro 6C** runs **ArduCopter**, use the files in this folder in Mission Planner.
> - If you want the exact same firmware as the Gazebo/ROS 2 simulation (**PX4**), use **QGroundControl** (`~/Downloads/QGroundControl-x86_64.AppImage`) instead.

---

## 1. Pre-configured files generated for Mission Planner

All files are derived from [NIDAR_BOM_AND_SYSTEM_SPECIFICATION.md](file:///home/kalpeshbauskar/nidar_rescueswarm/NIDAR_BOM_AND_SYSTEM_SPECIFICATION.md), [simulation/hardware/config.py](file:///home/kalpeshbauskar/nidar_rescueswarm/simulation/hardware/config.py), [simulation/dual/config.json](file:///home/kalpeshbauskar/nidar_rescueswarm/simulation/dual/config.json), and [simulation/dual/mission.py](file:///home/kalpeshbauskar/nidar_rescueswarm/simulation/dual/mission.py):

| File | Purpose |
| :--- | :--- |
| `nidar_drone1_arducopter.param` | ArduCopter 4.7+ baseline parameters for Drone 1 (`MAV_SYSID=1`) |
| `nidar_drone2_arducopter.param` | ArduCopter 4.7+ baseline parameters for Drone 2 (`MAV_SYSID=2`) |
| `nidar_drone1_search.waypoints` | 5-lane West sector lawnmower search (50,000 m², 25 m AGL, 3 m/s, RTL) |
| `nidar_drone2_search.waypoints` | 5-lane East sector lawnmower search (50,000 m², 25 m AGL, 3 m/s, RTL) |
| `nidar_drone1_zone.poly` | West sector boundary polygon (50,000 m²) |
| `nidar_drone2_zone.poly` | East sector boundary polygon (50,000 m²) |
| `nidar_full_search_fence.poly` | Combined 320 × 312.5 m (100,000 m²) arena fence |

Mission Planner's `~/.local/share/Mission Planner/config.xml` has also been updated to:
- Default firmware view: **`ArduCopter`** (was `ArduPlane`)
- Default map center: simulation origin (`47.397971, 8.546164`, zoom `16`)

### Key discrepancies / notes from the repo
- **Lane spacing:** `config.json` lists `"lane_spacing_m": 20`, while `mission.py` actually flies **5 lanes = 32 m spacing** across each 160 m wide zone. The `.waypoints` files match `mission.py`.
- **Battery pack:** Parameters use the ordered **Tattu 22,000 mAh 6S 25C LiPo** (`25.2 V` max, `22.2 V` nominal, `19.8 V` cutoff, 20% reserve = `4,400 mAh`). If switching to the alternate Revogreen 22.8 V LiHV solid-state pack, adjust `MOT_BAT_VOLT_MAX` and low/critical voltages accordingly.
- **Coordinates:** The `.waypoints` and `.poly` files use the simulation's Zurich origin (`47.397971, 8.546164`). **Do NOT fly these outdoors as-is** — regenerate them for your actual test field GPS coordinates first.

---

## 2. Live Steps Required Once Pixhawk Pro 6C Is Connected (USB-C, props OFF)

1. **Connect via USB-C data cable** and verify Linux detects `/dev/ttyACM0`:
   ```bash
   ls -la /dev/ttyACM* /dev/ttyUSB*
   ```
2. **Open Mission Planner** (`cd ~/MissionPlanner && mono MissionPlanner.exe`), select `/dev/ttyACM0` @ `115200` baud, click **CONNECT**.
3. **Backup existing parameters first** (*Config → Full Parameter List → Save to file*).
4. **Flash ArduCopter firmware** (only if switching to ArduPilot): *Setup → Install Firmware → ArduCopter (Quad)* (Pixhawk6C target).
5. **Load baseline parameters:** *Config → Full Parameter List → Load from file* → pick `nidar_drone1_arducopter.param` (or `drone2`) → click **Write Params**.
6. **Mandatory Hardware Calibrations** (*Setup → Mandatory Hardware*):
   - **Accel Calibration** (6-position) + **Level**
   - **Compass Calibration** (outdoors away from metal/power lines)
   - **Radio Calibration** (Skydroid T12 on Drone 1 / FlySky FS-i6 on Drone 2) + confirm **Flight Modes** switch (Loiter / AltHold / Guided / Auto / RTL / Land)
   - **ESC Calibration / Motor Test** (props OFF, verify spin order & direction for Quad-X)
   - **Power Monitor** (*Optional Hardware → Battery Monitor*): verify `BATT_MONITOR` & calibrate `BATT_VOLT_MULT` / `BATT_AMP_PERVLT` with a multimeter
   - **TFmini Plus LiDAR**: confirm UART vs I2C (`RNGFND1_TYPE=20` for serial, `25` for I2C) & verify downward readings in *Flight Data → Status → rangefinder1*
   - **ZED-F9P RTK GPS**: configure RTK base correction injection in *Setup → Optional Hardware → RTK/GPS Inject*
   - **5× MG90S Drop Servos** (`SERVO9`–`SERVO13`): kept disabled (`0`) in the param file — test open/close PWM limits on the bench before enabling
7. **Load Mission & Geofence** (*Plan* tab):
   - *Load File* → `nidar_drone1_search.waypoints` (or `drone2`) → verify altitudes (`25 m`) & home point → *Write WPs* (after updating to your real field coordinates).
   - *Fence → Polygon → Load from File* → `nidar_full_search_fence.poly` (if using polygon fence, set `FENCE_TYPE=7`).
8. **Safety Check:** Verify RTL (`FS_THR_ENABLE=1`, `FS_GCS_ENABLE=1`, `BATT_FS_LOW_ACT=2`) and geofence breach action (`FENCE_ACTION=1`) on the ground before your first tethered hover test.
