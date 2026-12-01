from setuptools import setup

package_name = "forestpilot_safety"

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
        "safety_supervisor = forestpilot_safety.supervisor:main",
        "clearance_server = forestpilot_safety.clearance:main",
    ]},
)
