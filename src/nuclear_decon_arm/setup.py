from setuptools import find_packages, setup

package_name = "nuclear_decon_arm"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="yongsoo",
    maintainer_email="kimyongsoo34@gmail.com",
    description="Isolated 2-tank wet spray drum decontamination arm & 32-cell coverage engine",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "decon_node = nuclear_decon_arm.decon_node:main",
        ],
    },
)
