from glob import glob
import os

from setuptools import find_packages, setup

package_name = "nuclear_intake_monitor_bridge"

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
    description="반입 라인 검사 모니터 브리지: ROS 2 카메라 노드 · conveyor 노드의 검사 결과 -> 검사 모니터 feed",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "monitor_bridge = nuclear_intake_monitor_bridge.bridge_node:main",
        ],
    },
)
