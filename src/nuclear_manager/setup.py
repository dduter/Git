from setuptools import find_packages, setup

package_name = "nuclear_manager"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="yongsoo",
    maintainer_email="yongsoo@rokey.local",
    description="Deterministic inspection rules, safety guard, and ALARA audit logger.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "manager_node = nuclear_manager.manager_node:main",
        ],
    },
)
