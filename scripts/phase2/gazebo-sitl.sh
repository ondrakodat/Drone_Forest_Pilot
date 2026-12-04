#!/usr/bin/env bash
set -euo pipefail

export PX4_GZ_WORLD="forest_${FOREST_SCENARIO}"
world_file="${XDG_DATA_HOME}/${PX4_GZ_WORLD}.sdf"
python3 /simulation/generate_world.py "$FOREST_SCENARIO" "$world_file" \
    --lidar-scan "${FORESTPILOT_LIDAR_SCAN:-forward}"

share=/opt/px4-gazebo/share/gz
export GZ_SIM_RESOURCE_PATH="$share/models"
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/px4-gazebo/lib/gz/plugins

low_load=${FORESTPILOT_SITL_LOW_LOAD:-0}
if [[ ${FORESTPILOT_SITL_COMPACT_RGB:-0} == 1 || $low_load == 1 ]]; then
    models="$XDG_DATA_HOME/models"
    mkdir -p "$models"
    cp -a "$share/models/OakD-Lite" "$models/"
    python3 - "$models/OakD-Lite/model.sdf" "$world_file" "$low_load" "${FORESTPILOT_SITL_LOW_LOAD_RATE:-0.5}" <<'PY'
from math import isfinite
from pathlib import Path
import sys
from xml.etree import ElementTree

model = Path(sys.argv[1])
tree = ElementTree.parse(model)
camera = tree.find(".//link[@name='camera_link']")
rgb = camera.find("sensor[@name='IMX214']")
if sys.argv[3] == "1":
    rate = float(sys.argv[4])
    if not isfinite(rate) or rate <= 0:
        raise ValueError("FORESTPILOT_SITL_LOW_LOAD_RATE must be finite and positive")
    camera.remove(rgb)
    depth = camera.find("sensor[@name='StereoOV7251']/camera/image")
    depth.find("width").text = "320"
    depth.find("height").text = "240"
    world = ElementTree.parse(sys.argv[2])
    world.find("world/physics/real_time_factor").text = str(rate)
    world.find("world/light/cast_shadows").text = "false"
    world.write(sys.argv[2], encoding="utf-8", xml_declaration=True)
else:
    image = rgb.find("camera/image")
    image.find("width").text = "640"
    image.find("height").text = "360"
    rgb.find("update_rate").text = "15"
tree.write(model, encoding="utf-8", xml_declaration=True)
PY
    export GZ_SIM_RESOURCE_PATH="$models:$GZ_SIM_RESOURCE_PATH"
    export LP_NUM_THREADS="${LP_NUM_THREADS:-4}"
fi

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
