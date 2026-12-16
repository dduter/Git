from glob import glob
import os

from setuptools import find_packages, setup

package_name = "nuclear_bolt_fastening"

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
    description="ARM #3 (Doosan P3020 + 볼트 러너) 오버팩 볼트 체결: 볼트 순서 · 다시 조이기 · 그만두기 · 체결 판정",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "arm3 = nuclear_bolt_fastening.fastening_node:main",
        ],
    },
)
