from setuptools import setup

package_name = "forestpilot_px4"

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
        "px4_telemetry = forestpilot_px4.telemetry:main",
        "px4_sitl_offboard = forestpilot_px4.offboard:main",
    ]},
)
