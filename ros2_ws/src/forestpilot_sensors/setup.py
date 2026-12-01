from setuptools import setup

package_name = "forestpilot_sensors"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "sensor_monitor = forestpilot_sensors.node:main",
        "camera_processor = forestpilot_sensors.camera:main",
        "lidar_processor = forestpilot_sensors.lidar:main",
    ]},
)
