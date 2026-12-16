"""순찰 Carter 덜어내기 (ros_graph_trim.py) 의 Isaac Sim 없이 도는 부분: 켜기 값 · TF 그래프 편집 계획."""
from pathlib import Path
import sys

import pytest

ISAACSIM_DIR = Path(__file__).resolve().parents[2]
for p in (ISAACSIM_DIR, ISAACSIM_DIR / "scene"):
    if str(p) not in sys.path:
        sys.path.append(str(p))

from nova_carter import ros_graph_trim as rt  # noqa: E402

G = "/World/Robots/NovaCarter/transform_tree_odometry"
ALL = {name: True for name in (rt.TICK_NODE, rt.QOS_NODE) + rt.QOS_USERS}


@pytest.mark.parametrize("text, want", [("", True), ("on", True), ("1", True), ("off", False), ("0", False)])
def test_trim_mode(text, want):
    assert rt.trim_mode(text) is want


def test_trim_mode_rejects_unknown():
    with pytest.raises(ValueError):
        rt.trim_mode("half")


def test_plan_gates_both_tf_trees_as_static_and_detaches_qos():
    plan = rt.plan_tf_edits(G, ALL, every=60)
    tick = f"{G}/on_playback_tick.outputs:tick"
    gate = f"{G}/{rt.GATE_NODE}"
    assert plan["create"] == [(rt.GATE_NODE, rt.GATE_TYPE)]
    assert (tick, f"{gate}.inputs:execIn") in plan["connect"]
    for name in rt.STATIC_TF_NODES:
        assert (tick, f"{G}/{name}.inputs:execIn") in plan["disconnect"]
        assert (f"{gate}.outputs:execOut", f"{G}/{name}.inputs:execIn") in plan["connect"]
        assert (f"{G}/{name}.inputs:staticPublisher", True) in plan["set"]
        assert (f"{G}/{name}.inputs:topicName", "tf_static") in plan["set"]
    assert (f"{gate}.inputs:step", 60) in plan["set"]
    # odom -> base_link 와 odom 발행은 프레임마다 그대로 (게이트에 잇지 않음)
    for name in ("ros2_publish_raw_transform_tree", "ros2_publish_odometry"):
        assert not any(dst.startswith(f"{G}/{name}.inputs:execIn") for _, dst in plan["connect"] + plan["disconnect"])
        assert (f"{G}/{rt.QOS_NODE}.outputs:qosProfile", f"{G}/{name}.inputs:qosProfile") in plan["disconnect"]
        assert (f"{G}/{name}.inputs:qosProfile", "") in plan["set"]


def test_plan_skips_missing_nodes():
    present = dict(ALL, tf_tree_base_link_to_chassis=False)
    plan = rt.plan_tf_edits(G, present)
    assert not any("tf_tree_base_link_to_chassis" in dst for _, dst in plan["connect"] + plan["disconnect"])
    assert any("tf_tree_base_link_to_sensors" in dst for _, dst in plan["connect"])
    no_tick = rt.plan_tf_edits(G, dict(ALL, on_playback_tick=False))
    assert no_tick["create"] == [] and no_tick["connect"] == []
    no_qos = rt.plan_tf_edits(G, dict(ALL, ros2_qos_profile=False))
    assert not any(src.endswith(".outputs:qosProfile") for src, _ in no_qos["disconnect"])


def test_plan_rejects_zero_period():
    with pytest.raises(ValueError):
        rt.plan_tf_edits(G, ALL, every=0)


def test_plan_sets_sensor_targets_only_when_given():
    targets = [f"/World/Robots/NovaCarter/chassis_link/sensors/front_RPLidar/RPLidar_S2E"]
    plan = rt.plan_tf_edits(G, ALL, sensor_targets=targets)
    assert (f"{G}/tf_tree_base_link_to_sensors.inputs:targetPrims", targets) in plan["set"]
    assert not any(attr.endswith("inputs:targetPrims") for attr, _ in rt.plan_tf_edits(G, ALL)["set"])
    gone = rt.plan_tf_edits(G, dict(ALL, tf_tree_base_link_to_sensors=False), sensor_targets=targets)
    assert not any(attr.endswith("inputs:targetPrims") for attr, _ in gone["set"])


def test_keep_targets_drops_sensor_prims_and_children_only():
    root = "/World/Robots/NovaCarter/chassis_link/sensors"
    targets = [f"{root}/front_hawk/Imu/Imu_Sensor", f"{root}/front_hawk/left/camera_left", f"{root}/front_RPLidar/RPLidar_S2E",
               f"{root}/chassis_imu/Imu_Sensor/child", f"{root}/chassis_imu/Imu_Sensor_2"]
    drop = [f"{root}/front_hawk/Imu/Imu_Sensor", f"{root}/chassis_imu/Imu_Sensor"]
    assert rt.keep_targets(targets, drop) == [f"{root}/front_hawk/left/camera_left", f"{root}/front_RPLidar/RPLidar_S2E",
                                              f"{root}/chassis_imu/Imu_Sensor_2"]
    assert rt.keep_targets(targets, []) == targets
