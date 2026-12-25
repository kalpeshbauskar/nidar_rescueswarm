# Rulebook check: NIDAR RescueSwarm (Track 1, Problem Statement 1)

Source: NIDAR 26-27 Rulebook, version 2.2, sections 8 and 9 and the RescueSwarm brief ("B" numbers below).
Checked on 25 December 2026, branch `live-data`.

## How to read the proof column

- **Simulator**: seen only with ArduCopter SITL, Gazebo or the test drone in `tests/fake_copter.py`. This is NOT proof for the real drone.
- **Real drone**: seen on the real Pixhawk 6C, with the log named. Logs stay on the ground station PC, they are not in git.
- **Calculation**: worked out from numbers or a movement model, never measured. `tests/test_realistic_missions.py` is such a model:
  it checks the distance between the drones, not detection, drops or the boundary.
- **None**: no proof yet.

**The complete rescue mission has never been flown with real drones.** Real proof exists for one drone only: live data,
settings, arming on the bench, and one pilot-flown Loiter flight that ended badly (see below).

### The real flight of 25 December (log `logs/20261225_075649`, UTC times)

- 03:13:28 armed by the pilot in LOITER. It hovered at about 4.8 m until 03:15:04.
- 03:15:07 it began to spin fast. It then fell from 5 m, current reached 108 A, and at 03:15:12 the drone reported
  `EKF variance`, `EKF Failsafe: changed to LAND Mode` and `GPS Glitch or Compass error`. The data stops there, still armed.
- This looks like a crash. The log does not show the cause. The GCS sent no command during this flight.
- Find the cause in the Pixhawk's own log before the next flight. This flight does not prove any landing or failsafe.

## Rules

| Rule | What it asks | File | Test | Proof |
|---|---|---|---|---|
| 8.4, 8.17, B5 | No internet, mobile or other outside network | whole `gcs/` | `tests/test_offline.py` | Simulator: link, all pages, take-off, landing and report with only the HM30 addresses, 0 DNS questions. See "Fails without internet" |
| 8.5 | Local radio link only, no cable in flight | `gcs/drone_hub.py`, `gcs/connect_page.py` | `tests/test_offline.py` | Real drone, D1 only: live data over HM30 and Jetson bridge (`logs/20261225_071631`, `_075649`). Range not measured |
| 8.8, B1 | Two or more drones as one system | `gcs/launcher.py`, `gcs/drone_hub.py` | `tests/test_stage1_app.py`, `tests/test_realistic_missions.py` | Simulator and calculation. START for two real drones is locked on purpose |
| 8.9, B2 | All drones together at most 25 kg | `simulation/hardware/config.py` | `tests/test_hardware_integration.py` | Calculation: 16.3 kg. **Weigh both drones** |
| 8.10, B7 | Take off and land inside 12 ft x 12 ft (3.66 m) | `gcs/logic.py` (`LAUNCH_SEP_M` = 3.0) | no test | **NOT MET with 3.0 m between the drones** (calculation), see gap 2. Real drone: none |
| 8.11 | Find up to 10 survivors and geotag them by itself | `nidar_ardupilot/onboard_mission.py`, `control_centre.py` (`SurvivorRegistry`) | `nidar_ardupilot/test_core.py` (camera, tracker) | Calculation, plus an older Gazebo run (`docs/judge_demo_checklist.md`, simulator). Real camera and real people: none |
| 8.12, B2 | Drop 200 g kits by itself | `nidar_ardupilot/onboard_mission.py` | `nidar_ardupilot/test_core.py` (delivery) | Calculation, plus the same older Gazebo run (simulator). Real drop: none |
| 8.13, B4 | One ground station, one screen | `gcs/main.py` | `tests/test_stage1_app.py`, `tests/test_theme.py` | Simulator for two drones. Real drone: D1 only |
| 8.14 mission status | Shown | `gcs/fly_page.py` | `tests/test_stage1_app.py` | Simulator |
| 8.14 live camera of each drone | Shown | `gcs/fly_page.py`, `gcs/video_rec.py` | `tests/test_video_rec.py` | Simulator (test pictures). Real camera: none |
| 8.14 position of each drone | Shown | `gcs/live_panel.py`, `control_centre.py` (map) | `tests/test_live_data_step1.py` | Real drone: D1 only (`logs/20261225_075649`). D2: simulator |
| 8.14 search area of each drone | Shown | `gcs/plan_page.py`, `gcs/fly_page.py` | `tests/test_stage1_unit.py`, `tests/test_stage1_app.py` | Simulator |
| 8.14 survivor locations | Shown with coordinates | `gcs/fly_page.py`, `gcs/report_page.py` | `tests/test_mission_record.py` (report) | Simulator |
| 8.14 kit delivery status | Shown | `gcs/fly_page.py`, `gcs/report_page.py` | `tests/test_mission_record.py` (report) | Simulator |
| 8.14 link and system health | Shown | `gcs/check_page.py`, `gcs/live_panel.py` | `tests/test_live_data_step1.py`, `tests/test_live_data_step2.py` | Real drone: D1 link, battery, GPS and pre-arm messages (`logs/20261225_075649`) |
| 8.14, 8.15 progress and one report | Area per drone, percent searched, survivors, kits, failsafes, aborts, link losses, interventions | `gcs/report_page.py`, `gcs/mission_record.py` | `tests/test_mission_record.py` (report) | Simulator |
| 8.15, B4 | Area split and shared tasks | `gcs/logic.py`, `nidar_ardupilot/onboard_mission.py` | `tests/test_stage1_unit.py`, `tests/test_realistic_missions.py` | Calculation and simulator |
| 8.16, B3, penalty 4 | Manual input after START: -50 each | `gcs/mission_record.py`, `gcs/fly_page.py` | `tests/test_mission_record.py` | Simulator |
| 8.18, penalties 2 and 3 | Stay inside the boundary: -20 each | `gcs/logic.py`, fence upload in `gcs/drone_hub.py` | `tests/test_stage1_unit.py` (routes stay inside) | Calculation. Real drone: the fence refused arming outside it (`vehicle outside fence`, `logs/20261225_075649`). In flight: none |
| 8.19 Return-to-Home | Works | `gcs/drone_hub.py` | `tests/sitl_single_flight_cycle.py` | Simulator. Real drone: none |
| 8.19 lost link | Drone acts by itself | drone setting `FS_GCS_ENABLE`, checked by `gcs/single_flight_logic.py` | `tests/sitl_single_flight_cycle.py` (link) | Simulator. Real drone: setting is on, action never tested |
| 8.19 low battery | Drone acts by itself | drone setting `BATT_FS_LOW_ACT`, checked by `gcs/single_flight_logic.py` | `tests/test_expert_mode.py` (setting must be on) | Simulator, for the setting only. The action itself was never tested |
| 8.19 mission abort, B8 | ABORT for all, LAND and RETURN HOME on every page, never held up by the intervention warning | `gcs/main.py`, `gcs/drone_hub.py` | `tests/test_mission_record.py` (never_delayed), `tests/test_theme.py` | Simulator. Real drone: none |
| B3 | Load the organisers' area file, 5 minutes setup | `gcs/plan_page.py`, SETUP clock in `gcs/main.py` | `tests/test_stage1_app.py` | Simulator. Not timed with people |
| B3 | At most 30 minutes flying | `--max-minutes` 28 in `nidar_ardupilot/onboard_mission.py` | no test of the limit itself | None |
| Score 5 | Bonus: done in half the time | mission clock in `gcs/main.py` | no test of a complete mission time | None |

Only people can check these: no ready-made airframe (8.2), at most two people for setup and one operator (B6), nothing
swapped after START (B3).

## What counts as a manual intervention in this GCS

- Counted, with a warning first: HOLD, waypoint upload, new plan, opening a kit bay, changing a setting, reboot.
- Counted without a warning, because the GCS does not send it: the pilot taking over with the radio.
- Not counted: LAND, RETURN HOME and ABORT (safety abort and emergency recall).
- The GCS has no button to tag a survivor by hand, so that cannot happen from here. The log has a place for it.
- The GCS cannot see a kit released by a switch on the radio. Count that by hand.

## Fails without internet

1. `tests/test_ssd_detector.py::test_ssd_weights_and_inference` downloads its model. It passes offline once the model file is
   in `~/.cache/torch/hub/checkpoints`. **`ros2_ws/.../ssd_person_node.py` loads the model the same way**, so start it once
   with internet on every computer that uses it, before the competition.
2. The scripts that download training data and 3D models need internet. They are not used in a mission.

`test_ssd_node_message_conversion` also fails, but with internet too: `cv_bridge` does not match the installed OpenCV.

## Open gaps

1. **Cause of the 25 December crash unknown.** No flight before it is found.
2. **Launch area.** Each drone is about 1.54 m across (0.98 m frame plus one 22 inch propeller). Even on the diagonal of the
   3.66 m square, their centres can be at most about 3.00 m (2.996 m) apart, so our 3.0 m leaves no room at all (calculation, each
   drone taken as a circle). Measure the real outline, then choose a smaller distance or another landing order. Landing outside costs 10 points per drone.
3. Two-drone START works only in the simulator, so the scored mission cannot be started for real yet.
4. Camera, detection, geotag accuracy, kit drop, failsafes, RETURN HOME and ABORT have no real-drone proof.
5. Two real drones have never been connected at the same time.
