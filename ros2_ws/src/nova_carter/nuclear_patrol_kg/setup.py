from glob import glob
from setuptools import setup

name = "nuclear_patrol_kg"
setup(
    name=name,
    version="0.1.0",
    packages=[name],
    package_data={name: ["ontology.yaml"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml", "README.md"]),
        ("share/" + name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "PyYAML"],
    entry_points={"console_scripts": ["patrol_replay = nuclear_patrol_kg.replay:main", "reasoner = nuclear_patrol_kg.live_node:main", "patrol_ask = nuclear_patrol_kg.ask:main", "patrol_graph = nuclear_patrol_kg.graph:main", "telemetry_collector = nuclear_patrol_kg.telemetry_collector:main", "patrol_causal_eval = nuclear_patrol_kg.causal_eval:main"]},
)
