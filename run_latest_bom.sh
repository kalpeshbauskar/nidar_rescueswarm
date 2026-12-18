#!/usr/bin/env bash
set -e

PROJECT_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$PROJECT_ROOT"

echo "=========================================================="
echo "  Configuring: FINAL ORDERED BOM SIMULATION (Final Ordered BOM.xlsx)"
echo "  - Battery: Tattu 22,000 mAh 6S 25C LiPo (22.2V / 488.4 Wh, 2.65 kg)"
echo "  - Motors: 4x Hobbywing X6-SE 280KV + 2270 Propeller Combo"
echo "  - Frame: Custom 3K CF Folding Frame (980 mm wheelbase, Z25 joints)"
echo "  - Navigation: GenX Ublox ZED-F9P RTK GNSS Receiver + Helix Antenna (1cm CEP)"
echo "  - Base Station: CORS Survey-Grade L1+L2+L5 Industrial Antenna"
echo "  - Camera & Compute: Arducam IMX477 HQ 12.3MP (63 deg) + Jetson Orin Nano Super"
echo "  - Quick-Release: 5x MG90S Metal Gear Servos on 5-Slot Drop Rack"
echo "  - Sensors: Benewake TFmini Plus LiDAR (0.1-12m, 100Hz) + Centimeter-Level RTK"
echo "  - Loaded AUW: 8.148 kg (5 pkgs) / Dry Mass: 7.148 kg | T/W: 2.95:1"
echo "=========================================================="

source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-select nidar_vision > /dev/null 2>&1
cd "$PROJECT_ROOT"

echo "Launching Latest BOM Simulation..."
exec ./run_nidar_demo.sh "$@"
