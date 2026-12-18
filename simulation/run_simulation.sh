#!/usr/bin/env bash
set -e
source /home/aastha/nidar_rescueswarm/simulation/env.sh
exec python /home/aastha/nidar_rescueswarm/simulation/run_simulation.py "$@"
