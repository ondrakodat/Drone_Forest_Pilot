#!/usr/bin/env bash
set -euo pipefail

export PX4_GZ_WORLD="forest_${FOREST_SCENARIO}"
world_file="${XDG_DATA_HOME}/${PX4_GZ_WORLD}.sdf"
python3 /simulation/generate_world.py "$FOREST_SCENARIO" "$world_file" \
    --lidar-scan "${FORESTPILOT_LIDAR_SCAN:-forward}"

share=/opt/px4-gazebo/share/gz
export GZ_SIM_RESOURCE_PATH="$share/models"
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/px4-gazebo/lib/gz/plugins

gz sim -s -r --headless-rendering "$world_file" &
gazebo=$!
px4-gazebo -d &
sitl=$!

cleanup() {
    kill "$sitl" "$gazebo" 2>/dev/null || true
    wait "$sitl" "$gazebo" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 0' TERM INT
wait -n "$sitl" "$gazebo"
