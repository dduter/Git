from setuptools import setup

setup(
    name="nuclear_vision",
    version="0.1.0",
    packages=["nuclear_vision"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/nuclear_vision"]),
        ("share/nuclear_vision", ["package.xml"]),
    ],
    entry_points={
        "console_scripts": ["scanner_node = nuclear_vision.scanner_node:main"],
    },
)
