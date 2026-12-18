#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source /home/aastha/ros2_ws/install/setup.bash
source /home/aastha/nidar_rescueswarm/ros2_ws/install/setup.bash
source /home/aastha/nidar_rescueswarm/venv/bin/activate
cd simulation/dual
time python3 run.py --headless
