#!/usr/bin/env bash
set -e
source /home/aastha/nidar_rescueswarm/simulation/env.sh
exec /usr/bin/gz sim --render-engine ogre -r /home/aastha/nidar_rescueswarm/simulation/worlds/flood_zone_drone.sdf "$@"
