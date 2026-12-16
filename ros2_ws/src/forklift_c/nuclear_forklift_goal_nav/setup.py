from glob import glob
import os

from setuptools import find_packages, setup

package_name = "nuclear_forklift_goal_nav"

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
    description="Forklift C 목적지 주행: ForkliftNavigate 액션을 받아 Isaac Sim (goal_nav.sh --ros) 에 명령을 보내고 진행 상황을 돌려줌",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "goal_nav = nuclear_forklift_goal_nav.goal_nav_node:main",
            "send_goal = nuclear_forklift_goal_nav.send_goal:main",
        ],
    },
)
