from glob import glob
import os
from setuptools import find_packages, setup

package_name = "nuclear_fleet_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "maps"), glob("maps/*")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="yongsoo",
    maintainer_email="yongsoo@rokey.local",
    description="Autonomous patrol (Nova Carter) and future Forklift B fleet navigation.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "generate_facility_map = nuclear_fleet_nav.map_generator:main",
            "manager = nuclear_fleet_nav.patrol_manager_node:main",
            "navigator = nuclear_fleet_nav.patrol_navigator_node:main",
            "inspector = nuclear_fleet_nav.patrol_inspector_node:main",
            "patrol_manager_node = nuclear_fleet_nav.patrol_manager_node:main",
            "patrol_navigator_node = nuclear_fleet_nav.patrol_navigator_node:main",
            "patrol_inspector_node = nuclear_fleet_nav.patrol_inspector_node:main",
        ],
    },
)
