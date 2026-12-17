from glob import glob
import os
from setuptools import find_packages, setup

package_name = "nuclear_dashboard"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["static/*.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=["setuptools", "Flask"],
    zip_safe=True,
    maintainer="yongsoo",
    maintainer_email="yongsoo@rokey.local",
    description="Drum inventory SQLite DB node, Flask web dashboard, and patrol KG integration.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "db_node = nuclear_dashboard.db_node:main",
            "web_server = nuclear_dashboard.web_server:main",
            "export_db_moves = nuclear_dashboard.patrol_bridge:main",
        ],
    },
)
