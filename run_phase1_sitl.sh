#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$PROJECT_ROOT"

source /opt/ros/jazzy/setup.bash
source "$PROJECT_ROOT/venv/bin/activate"
set -u

export NIDAR_PROFILE=phase1
export GZ_PARTITION=nidar_phase1_sitl
export GZ_IP=127.0.0.1
export GZ_CONFIG_PATH=/usr/share/gz
export GZ_SIM_RESOURCE_PATH="$PROJECT_ROOT/simulation/imported/PX4-Autopilot/Tools/simulation/gz/models:/home/kalpeshbauskar/PX4-Autopilot/Tools/simulation/gz/models:$PROJECT_ROOT/simulation/imported/humans"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/home/kalpeshbauskar/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins"
export PATH="/usr/bin:/opt/ros/jazzy/opt/gz_tools_vendor/bin:/home/kalpeshbauskar/PX4-Autopilot/build/px4_sitl_default/bin:$PATH"

echo "=== Rebuilding Phase-1 Gazebo world (no payload, no camera, box collisions) ==="
python3 "$PROJECT_ROOT/simulation/dual/build_world.py" --profile phase1

echo "=== Phase-1 Hardware Profile Summary ==="
python3 -m simulation.hardware.config

echo "=== Running Phase-1 MAVLink SITL Verification Suite ==="
python3 "$PROJECT_ROOT/tools/phase1_sitl_runner.py" --report "$PROJECT_ROOT/phase1_sitl_report.json" "$@"
