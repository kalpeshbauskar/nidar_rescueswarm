# NIDAR onboard mission, ArduCopter version

For ArduCopter 4.4.4. Replaces the older PX4 package (`nidar_onboard.zip`). Do not mix the two.
Follow the guide "From manual flight to the full autonomous mission", in order.

Tested only in ArduPilot's simulator (Copter 4.4.4, simulated detections). Not yet flown on a real drone.

- Laptop: `python make_search_plan.py area.kml --home LAT,LON --hfov ANGLE`
- Laptop: `python upload_plan.py search_drone1.plan --port COM5` (Mission Planner closed)
- Jetson: `./run_onboard.sh --hfov ANGLE` (search only; add `--allow-delivery` to drop kits)
- Self-test: `python3 test_core.py`
