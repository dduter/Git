from glob import glob
import os

from setuptools import find_packages, setup

package_name = "nuclear_intake"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="wonjun",
    maintainer_email="noreply@rokey.local",
    description="반입 라인 ROS 2 제어 (nuclear_manager -> conveyor -> ARM #1 · ARM #2 · 카메라)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "conveyor = nuclear_intake.conveyor_node:main",
            "camera = nuclear_intake.camera_node:main",
            "arm1 = nuclear_intake.arm_node:main_arm1",
            "arm2 = nuclear_intake.arm_node:main_arm2",
        ],
    },
)
