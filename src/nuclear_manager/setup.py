from glob import glob
import os
from setuptools import find_packages, setup

package_name = "nuclear_manager"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="yongsoo",
    maintainer_email="yongsoo@rokey.local",
    description="Central facility orchestrator, industrial safety supervisor, ALARA audit logger, and SCADA dashboard.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "manager_node = nuclear_manager.manager_node:main",
            "mock_facility_servers = nuclear_manager.mock_facility_servers:main",
        ],
    },
)
