from setuptools import Extension, setup

package_name = "forestpilot_mapping"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    ext_modules=[
        Extension(
            package_name + "._voxel_rays",
            sources=[package_name + "/voxel_rays.cpp"],
            language="c++",
            extra_compile_args=["-std=c++17", "-Wall", "-Wextra", "-Wpedantic"],
        ),
    ],
    entry_points={"console_scripts": ["occupancy_mapper = forestpilot_mapping.node:main"]},
)
