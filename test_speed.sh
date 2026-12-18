#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source /home/aastha/ros2_ws/install/setup.bash
source /home/aastha/nidar_rescueswarm/ros2_ws/install/setup.bash
source /home/aastha/nidar_rescueswarm/venv/bin/activate

cd simulation/dual
python3 build_world.py
python3 patch_wind.py 0 dual_rescue.sdf
timeout 60 python3 run.py --headless
