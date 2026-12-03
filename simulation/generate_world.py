"""Generate a deterministic Gazebo world from the checked-in layouts."""

import argparse
import json
from math import cos, pi, sin
from pathlib import Path
from xml.etree import ElementTree as ET

SCENARIOS = Path(__file__).with_name("scenarios")
WORLD_SYSTEMS = {
    "physics": "Physics",
    "user-commands": "UserCommands",
    "scene-broadcaster": "SceneBroadcaster",
    "imu": "Imu",
    "air-pressure": "AirPressure",
    "navsat": "NavSat",
    "magnetometer": "Magnetometer",
    "sensors": "Sensors",
}
LIDAR_SCANS = {
    "forward": ((181, -0.9, 0.9), (13, -0.22, 0.22)),
    "panoramic": ((145, -pi, pi), (17, -1.4, 1.4)),
    "panoramic-upper": ((145, -pi, pi), (17, -0.22, 1.4)),
}


def element(parent, tag, value=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    if value is not None:
        child.text = str(value)
    return child


def vector(*values):
    return " ".join(f"{value:.6g}" for value in values)


def static_link(world, name, x=0, y=0):
    model = element(world, "model", name=name)
    element(model, "static", "true")
    element(model, "pose", vector(x, y, 0, 0, 0, 0))
    return element(model, "link", name="link")


def solid(link, name, shape, geometry, pose, color):
    for role in ("collision", "visual"):
        part = element(link, role, name=f"{name}_{role}")
        element(part, "pose", vector(*pose))
        dimensions = element(element(part, "geometry"), shape)
        for key, value in geometry.items():
            element(dimensions, key, value)
        if role == "visual":
            material = element(part, "material")
            element(material, "ambient", color)
            element(material, "diffuse", color)


def add_tree(world, index, x, y, radius, height):
    link = static_link(world, f"tree_{index:02}", x, y)
    solid(
        link, "trunk", "cylinder", {"radius": radius, "length": height},
        (0, 0, height / 2, 0, 0, 0), "0.29 0.17 0.1 1",
    )
    for level, fraction in enumerate((0.55, 0.77), start=1):
        length = 0.85 + radius * (3 - level)
        yaw = index * 2.4 + (level - 1) * 2.0
        width = radius * 0.65
        solid(
            link, f"branch_{level}", "box", {"size": vector(length, width, width)},
            (0.44 * length * cos(yaw), 0.44 * length * sin(yaw), height * fraction, 0, -0.3, yaw),
            "0.37 0.22 0.12 1",
        )


def add_lidar(vehicle, scan_profile):
    link = element(vehicle, "link", name="lidar_link")
    element(link, "pose", "0.16 0 0.34 0 0 0", relative_to="base_link")
    inertial = element(link, "inertial")
    element(inertial, "mass", 0.04)
    inertia = element(inertial, "inertia")
    for axis in ("ixx", "iyy", "izz"):
        element(inertia, axis, 0.00001)

    joint = element(vehicle, "joint", name="lidar_mount", type="fixed")
    element(joint, "parent", "base_link")
    element(joint, "child", "lidar_link")

    sensor = element(link, "sensor", name="forest_lidar", type="gpu_lidar")
    element(sensor, "topic", "/forestpilot_sim/lidar")
    element(sensor, "gz_frame_id", "lidar_link")
    element(sensor, "update_rate", 12)
    element(sensor, "always_on", "true")
    lidar = element(sensor, "lidar")
    scan = element(lidar, "scan")
    for name, (samples, minimum, maximum) in zip(("horizontal", "vertical"), LIDAR_SCANS[scan_profile]):
        axis = element(scan, name)
        element(axis, "samples", samples)
        element(axis, "resolution", 1)
        element(axis, "min_angle", minimum)
        element(axis, "max_angle", maximum)
    ranges = element(lidar, "range")
    element(ranges, "min", 0.2)
    element(ranges, "max", 20.0)
    element(ranges, "resolution", 0.01)


def generate_world(scenario, layout, lidar_scan="forward"):
    prepared = "test_map" in layout
    sdf = ET.Element("sdf", version="1.9")
    world = element(sdf, "world", name=f"forest_{scenario}")
    physics = element(world, "physics", name="forest_step", type="ignored")
    element(physics, "max_step_size", 0.004)
    element(physics, "real_time_factor", 1.0)
    element(world, "gravity", "0 0 -9.80665")
    element(world, "magnetic_field", "0.000006 0.000023 -0.000042")
    element(world, "atmosphere", type="adiabatic")
    coordinates = element(world, "spherical_coordinates")
    for tag, value in {
        "surface_model": "EARTH_WGS84", "world_frame_orientation": "ENU",
        "latitude_deg": 47.4, "longitude_deg": 8.55, "elevation": 0.0,
    }.items():
        element(coordinates, tag, value)

    for filename, name in WORLD_SYSTEMS.items():
        if prepared and name == "Sensors":
            continue
        plugin = element(world, "plugin", filename=f"gz-sim-{filename}-system", name=f"gz::sim::systems::{name}")
        if name == "Sensors":
            element(plugin, "render_engine", "ogre2")

    scene = element(world, "scene")
    element(scene, "ambient", "0.45 0.48 0.45 1")
    element(scene, "background", "0.67 0.77 0.81 1")
    light = element(world, "light", name="sun", type="directional")
    element(light, "direction", "0.3 0.45 -0.85")
    element(light, "diffuse", "0.9 0.86 0.74 1")
    element(light, "cast_shadows", "true")

    solid(
        static_link(world, "ground"), "floor", "box", {"size": "36 36 0.5"},
        (0, 0, -0.25, 0, 0, 0), layout.get("floor_color", "0.29 0.36 0.19 1"),
    )
    if "ceiling_height" in layout:
        solid(static_link(world, "ceiling"), "slab", "box", {"size": "22 14 0.3"},
              (6, 0, layout["ceiling_height"] + 0.15, 0, 0, 0), "0.66 0.69 0.72 1")
    for index, tree in enumerate(layout["trees"], start=1):
        add_tree(world, index, *tree)
    for index, (x, y, length, width, height, yaw) in enumerate(layout["obstacles"], start=1):
        solid(
            static_link(world, f"obstacle_{index:02}", x, y), "block", "box",
            {"size": vector(length, width, height)}, (0, 0, height / 2, 0, 0, yaw),
            "0.38 0.36 0.31 1",
        )
    for index, box in enumerate(layout.get("elevated_boxes", ()), start=1):
        x, y, z = box["center"]
        solid(
            static_link(world, f"elevated_{index:02}", x, y), "block", "box",
            {"size": vector(*box["size"])}, (0, 0, z, 0, 0, 0), "0.72 0.47 0.24 1",
        )

    vehicle = element(world, "model", name="x500_depth_0")
    element(vehicle, "pose", "0 0 0.25 0 0 0")
    element(element(vehicle, "include", merge="true"), "uri", "model://x500_depth")
    if not prepared:
        add_lidar(vehicle, lidar_scan)
    odometry = element(
        vehicle, "plugin", filename="gz-sim-odometry-publisher-system", name="gz::sim::systems::OdometryPublisher",
    )
    element(odometry, "dimensions", 3)
    element(odometry, "odom_frame", "odom")
    element(odometry, "robot_base_frame", "base_link")
    element(odometry, "odom_publish_frequency", 50)
    ET.indent(sdf)
    return ET.ElementTree(sdf)


def main():
    layouts = {}
    for path in sorted(SCENARIOS.glob("*.json")):
        for name, layout in json.loads(path.read_text(encoding="utf-8")).items():
            if name in layouts:
                raise ValueError(f"duplicate world scenario {name}")
            layouts[name] = layout
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=layouts)
    parser.add_argument("output", type=Path)
    parser.add_argument("--lidar-scan", default="forward", choices=LIDAR_SCANS)
    args = parser.parse_args()
    generate_world(args.scenario, layouts[args.scenario], args.lidar_scan).write(
        args.output, encoding="utf-8", xml_declaration=True
    )


if __name__ == "__main__":
    main()
