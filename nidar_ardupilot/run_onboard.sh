#!/bin/bash
# Starts camera + detector + mission on the Jetson.
# Extra words are passed on, for example: ./run_onboard.sh --allow-delivery
# To send live video to a laptop:  VIDEO_TO=192.168.144.30 ./run_onboard.sh
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
PY=~/nidar-venv/bin/python
CAM="nvarguscamerasrc sensor-id=0 ! video/x-raw(memory:NVMM),width=1920,height=1080,framerate=30/1"
OUT="nvvidconv ! video/x-raw,format=BGRx ! videoconvert"
if [ -n "$VIDEO_TO" ]; then
  export GSCAM_CONFIG="$CAM ! tee name=t t. ! queue leaky=2 ! nvvidconv ! video/x-raw,format=I420,width=1280,height=720 ! x264enc tune=zerolatency speed-preset=ultrafast bitrate=2000 key-int-max=30 ! h264parse ! rtph264pay config-interval=1 ! udpsink host=$VIDEO_TO port=5600 sync=false t. ! queue ! $OUT"
else
  export GSCAM_CONFIG="$CAM ! $OUT"
fi
trap 'kill $(jobs -p) 2>/dev/null' EXIT
ros2 run gscam gscam_node &
$PY person_detector.py &
$PY onboard_mission.py "$@"
