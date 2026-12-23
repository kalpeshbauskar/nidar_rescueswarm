# NIDAR RescueSwarm: handover to Aastha

Date: 23 December 2026. Read this first, and give it to your AI assistant before any task.

## 1. Who does what

| Person | Work |
|---|---|
| Aastha | ArduPilot mission software, ArduCopter simulator, Mission Planner setup, control centre |
| Kalpesh | Gazebo runs, detection model, shadow check, real drone with the hardware team |

Do not both edit the same file at the same time.

## 2. The mission

1. The organisers give an area file during the 5 minute setup.
2. The laptop splits it into two halves, one per drone.
3. Both drones scan everything first. Drone 1 flies at 25 m, Drone 2 at 30 m.
4. The Jetson finds people and saves their positions.
5. Each drone then delivers up to 5 kits, returns and lands.

Limits: 30 minutes, with a bonus for finishing within 15. After the start, the only operator actions allowed are abort and emergency recall. Any other manual input costs 50 points.

## 3. What runs where

| Part | Runs on | Job |
|---|---|---|
| ArduCopter 4.4.4 | Pixhawk 6C | Flies the drone |
| nidar_ardupilot | Jetson and laptop | Search plan, detection, geotags, delivery plan |
| Mission Planner | Windows laptop | Settings, uploads, monitoring |
| control_centre.py | Laptop | One screen for both drones |
| SIYI HM30 | Drone and ground | Video, data and pilot control |

IMPORTANT: The Gazebo simulation and simulation/dual/mission.py use PX4. The real drone uses ArduCopter. Never load PX4 settings on the real drone, and never run mission.py on it.

## 4. Current status

Working:
- The real drone has been flown by hand.
- nidar_ardupilot has flown in the ArduCopter simulator with simulated detections: 10 of 10 people mapped, 9 kits dropped by two drones.
- The second Kaggle model found 8.9 of 10 people in unseen test photos. It has not been tested on our own camera.
- In Gazebo, one run after the coordination fix found 10 of 10 people with no separation abort.

Not working or not done:
- That Gazebo run had 221 false alarms, delivered 1 kit and hit the 30 minute limit. Kalpesh is fixing this.
- control_centre.py reads only simulator data, shows fixed fake values, and crashes at line 1915.
- nidar_ardupilot has not flown on real hardware. It cannot yet share survivors between drones, re-centre before a drop or make the drones land in order.
- RTK is not mounted.

## 5. Get the newest code

Your clone is from 17 December. Kalpesh must push gcs-fix first. Check with:

    git fetch origin
    git branch -r

Continue only when origin/gcs-fix is listed. First back up your Humble work:

    cd ~/nidar_rescueswarm
    git push -u origin aastha-port-v2

Then start from the newest code:

    git checkout -b aastha-ardupilot origin/gcs-fix
    ls nidar_ardupilot

If nidar_ardupilot is missing, ask Kalpesh to add it to gcs-fix and push again.

Your Humble changes stay safe on aastha-port-v2. Merge them only if you will keep running Gazebo.

## 6. Task order

Finish and check each task before starting the next.

### Task 1: ArduCopter simulator

Run these one at a time in Ubuntu:

    cd ~
    git clone --recurse-submodules -b Copter-4.4.4 https://github.com/ArduPilot/ardupilot.git
    cd ~/ardupilot
    Tools/environment_install/install-prereqs-ubuntu.sh -y
    . ~/.profile
    cd ~/ardupilot/ArduCopter
    ../Tools/autotest/sim_vehicle.py -v ArduCopter --console --map

Done when a drone appears on the map and the console shows it is ready.

### Task 2: Mission Planner connected to the simulator

Mission Planner runs on Windows, and the simulator runs in Ubuntu. Start the simulator with:

    cd ~/ardupilot/ArduCopter
    ../Tools/autotest/sim_vehicle.py -v ArduCopter --console --out=udp:$(ip route show default | awk '{print $3}'):14550

In Mission Planner choose UDP, press Connect and use port 14550. If nothing arrives, check whether Windows Firewall is blocking it.

Practise on the simulated drone: Loiter, a small Auto mission, a fence, and RTL.

Done when the simulated drone flies a small Auto mission and returns by itself.

### Task 3: Run nidar_ardupilot in the simulator

Give your AI assistant this:

    Read HANDOVER_AASTHA.md and every file in nidar_ardupilot/. Run test_core.py and show the real output. Then explain in simple steps how to run one drone, and after that two drones with system IDs 1 and 2, in the ArduCopter 4.4.4 simulator with simulated detections. If a test tool is missing, tell me before creating it. Do not change the mission logic. Never connect to a real drone.

Done when one drone, then two drones, finish the search and delivery in the simulator.

### Task 4: Control centre

    Read HANDOVER_AASTHA.md, all of control_centre.py and every file in nidar_ardupilot/. Update control_centre.py only. Never display a value that was not received.

    1. Fix the crash: DroneTelemetry has no hover_throttle, but line 1915 uses it. Show "--" when there is no value.
    2. Add --source mavlink using pymavlink, with --drone1 and --drone2 connection strings. Check system IDs 1 and 2. This mode must run without ROS. Keep the ROS source for Gazebo.
    3. Show mode, armed, position, height, speed, battery, GPS/RTK fix, satellites and current waypoint.
    4. Read onboard_mission.py for the exact NIDAR messages. Use them for plan ok, survivors, bays closed and kit drops. List anything needed that is never sent.
    5. Show "--" until data arrives. After 2 s without a heartbeat show a red NO LINK and grey out old values. Remove all fixed status text.
    6. Load both search plan files. Draw the boundary, both areas, routes, drones, home and numbered survivors on a large map.
    7. Show one survivor list with ID, full coordinates, drone and status. Mark possible duplicates; do not hide them.
    8. Show search %, survivors found, kits dropped, and a timer from the first take-off with 15 and 30 minute marks.
    9. Show both videos from configurable UDP H.264 ports.
    10. Add one command only: ABORT ALL / RETURN HOME. After confirmation send RTL to both drones, show whether each accepted, and retry if not. Add no arm, start, waypoint, drop or tagging buttons.
    11. Save all telemetry, messages and commands in logs/<date_time>/.

    Test with no drones, two simulated drones, one link lost for 10 s, and ABORT. Never connect to a real drone. Show the real output and a screenshot. Do not commit.

Done when both simulated drones appear live, NO LINK works, and ABORT brings both home.

### Task 5: Missing mission features

Add one at a time to nidar_ardupilot, and test each in the simulator:

1. Stationary check. Accept a person only after several sightings at the same ground position. Reject anything that moves with the drone, such as its shadow. Copy the logic from Kalpesh's Gazebo version once it works.
2. Better search lanes. Try different lane angles on irregular fields and choose the fastest plan.
3. Survivor sharing. If one half has more than 5 people, the other drone takes the extras. If the link fails, each drone serves its own half.
4. Landing order. The second drone waits at its own height until the first has landed.
5. Camera re-centring before the drop. The Jetson currently never steers, so agree the design with Kalpesh before writing it.

### Task 6: Kit release

The kits use a five-bay pod called the Flush Pod, with one servo per door. The Pixhawk opens the doors as part of the mission. Outputs are 9 to 13. The settings are in Step 6 of the flight guide.

## 7. Rules

Code:
- Commit and push at the end of every session.
- Join work into gcs-fix through a Pull Request.
- Never force-push.
- Do not change a test, score or safety limit just to make something pass.

Real drone:
- Only tested code that both of you have agreed on goes on the real drone.
- Test on the bench with the propellers off first.
- The pilot always keeps a hand on the Loiter switch.
- Test kit drops on dummies only, never over people.

## 8. Where to find more

- Flight guide, with all settings and wiring: https://claude.ai/artifact/K9eMwndyPwZoaBphM7a2Jt (Kalpesh must share it with you)
- Rulebook: https://www.nidar.org.in/NIDAR-26-27-Rulebook-Ver_2_2.pdf

## 9. Questions for Kalpesh

- What is the measured weight of the finished drone with its battery? The files show 7.148/8.148 kg and 7.810/8.810 kg.
- How many HM30 sets do we have? Two drones need two full sets, unless SIYI confirms otherwise.
