"""ROS 2 발행 설정 · 로봇 / 카메라 고르기 · 찍은 사진 보내기 · 실행 스크립트 옵션 (Isaac Sim 없이)."""
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCENE_DIR))
sys.path.insert(0, str(SCENE_DIR.parent))

from conveyor_diverter import overpack_cell as oc  # noqa: E402
from conveyor_diverter import palletizer as pz  # noqa: E402
from conveyor_diverter import ros_bridge as rb  # noqa: E402
from intake_inspection import gate_camera as gc  # noqa: E402
from intake_inspection import inspection as ins  # noqa: E402

FEATURE_DIR = SCENE_DIR / "conveyor_diverter"
ARM1 = "/World/Robots/ARM1_Fanuc700E/root_joint"
ARM2 = "/World/Robots/ARM2_Fanuc700E/root_joint"


@pytest.fixture(autouse=True)
def _clean_env(monkeypatch):
    for name in (rb.ROS_ENV, rb.ROBOTS_ENV, rb.CAMERAS_ENV, "INTAKE_ROS_CAMERA_HZ"):
        monkeypatch.delenv(name, raising=False)


def test_off_unless_turned_on(monkeypatch):
    assert rb.enabled() is False
    monkeypatch.setenv(rb.ROS_ENV, "on")
    assert rb.enabled() is True
    monkeypatch.setenv(rb.ROS_ENV, "maybe")
    with pytest.raises(ValueError):
        rb.enabled()


def test_default_plan_sends_both_inspection_cameras_with_depth():
    plan = rb.load_plan()
    assert plan.clock_topic == "/clock"
    assert plan.robots is None                                   # 스테이지에서 찾은 로봇 모두
    assert [c.name for c in plan.cameras] == ["cam1", "entrance"]
    for cam in plan.cameras:
        assert cam.streams == ("rgb", "depth", "camera_info")   # Cam1 도 깊이를 보냄
    assert plan.cameras[0].topic("depth") == "/intake/cam1/depth"
    assert plan.cameras[1].topic("rgb") == "/intake/entrance/rgb"


def test_configured_cameras_are_the_inspection_cameras():
    """설정의 카메라는 gate_camera.yaml 에 있고, 검사가 찍는 장면의 카메라와 같아야 모두 나갑니다."""
    names = {c.name for c in rb.load_plan().cameras}
    assert names <= set(gc.load_specs())
    assert names == {shot.camera for shot in ins.load_plan().shots}


def test_selection_env(monkeypatch):
    assert rb.selection(rb.ROBOTS_ENV) is None
    for text, want in (("all", None), ("ALL", None), ("none", ()), ("cam1, entrance", ("cam1", "entrance"))):
        monkeypatch.setenv(rb.CAMERAS_ENV, text)
        assert rb.selection(rb.CAMERAS_ENV) == want
    for bad in ("cam-1", ",", "cam1;entrance"):
        monkeypatch.setenv(rb.CAMERAS_ENV, bad)
        with pytest.raises(ValueError):
            rb.selection(rb.CAMERAS_ENV)


def test_camera_selection(monkeypatch):
    monkeypatch.setenv(rb.CAMERAS_ENV, "entrance")
    assert [c.name for c in rb.load_plan().cameras] == ["entrance"]
    monkeypatch.setenv(rb.CAMERAS_ENV, "none")
    assert rb.load_plan().cameras == ()
    monkeypatch.setenv(rb.CAMERAS_ENV, "cam2")                  # 설정에 없는 카메라
    with pytest.raises(ValueError):
        rb.load_plan()


def test_inspection_cameras_are_sent_even_when_not_selected(monkeypatch):
    monkeypatch.setenv(rb.CAMERAS_ENV, "none")
    plan = rb.load_plan(required=["cam1", "entrance"])          # --control ros: 카메라 노드가 판정하는 카메라
    assert [c.name for c in plan.cameras] == ["cam1", "entrance"] and plan.forced == ("cam1", "entrance")
    monkeypatch.setenv(rb.CAMERAS_ENV, "entrance")
    plan = rb.load_plan(required=["cam1"])
    assert [c.name for c in plan.cameras] == ["cam1", "entrance"] and plan.forced == ("cam1",)
    with pytest.raises(ValueError):
        rb.load_plan(required=["cam2"])                          # 설정에 없는 카메라
    assert rb.load_plan().forced == () and rb.load_plan().image_qos_depth == rb.IMAGE_QOS_DEPTH


def test_image_topics_are_what_the_camera_nodes_subscribe():
    plan = rb.load_plan()
    topics = rb.image_topics(plan, ["cam1"])
    assert topics == {"cam1": {"rgb": "/intake/cam1/rgb", "depth": "/intake/cam1/depth"}}
    assert set(rb.image_topics(plan, ["cam1", "entrance", "cam2"])) == {"cam1", "entrance"}


def test_config_rejects_bad_values(tmp_path):
    good = rb.CONFIG.read_text(encoding="utf-8")
    for old, new in (('joint_state_topic: "joint_states"', 'joint_state_topic: "/joint_states"'),   # 로봇 이름 아래여야 함
                     ('root: "/World/Robots"', 'root: "World/Robots"'),
                     ("streams: [rgb, depth, camera_info]\n  entrance", "streams: [rgb, ir]\n  entrance"),
                     ('namespace: "/intake/entrance"', 'namespace: "/intake/cam1"'),          # 토픽이 겹침
                     ('namespace: "/intake/cam1"', 'namespace: "/intake/cam 1"'),
                     ("image_qos_depth: 6", "image_qos_depth: 0")):
        assert old in good
        path = tmp_path / "ros_bridge.yaml"
        path.write_text(good.replace(old, new, 1), encoding="utf-8")
        with pytest.raises(ValueError):
            rb.load_plan(path)


def test_robot_namespace_is_the_robot_name():
    plan = rb.load_plan()
    robots, missing = rb.pick_robots(plan, [ARM1, ARM2])
    assert robots == {"ARM1_Fanuc700E": ARM1, "ARM2_Fanuc700E": ARM2} and missing == []
    assert plan.joint_state_topic_of("ARM1_Fanuc700E") == "/ARM1_Fanuc700E/joint_states"
    # root 밖의 articulation 은 로봇이 아니고, 한 로봇에 articulation 이 둘이면 첫 번째
    found = rb.find_robots(plan, ["/World/Other/Arm/root_joint", ARM1, "/World/Robots/ARM1_Fanuc700E/extra"])
    assert found == {"ARM1_Fanuc700E": ARM1}


def test_robot_names_follow_the_line_configs():
    """ARM #1 · ARM #2 의 prim (diverter.yaml, repack.yaml) 이 robots.root 바로 아래에 있어 그 이름이 네임스페이스가 됩니다."""
    plan = rb.load_plan()
    names = [rb.robot_name(path + "/root_joint", plan.robots_root) for path in (pz.load_spec().robot_path,
                                                                               oc.load_cell().robot_path)]
    assert names == ["ARM1_Fanuc700E", "ARM2_Fanuc700E"]


def test_robot_selection_ignores_case_and_reports_missing(monkeypatch):
    monkeypatch.setenv(rb.ROBOTS_ENV, "arm1_fanuc700e,ARM2_Fanuc700E")
    robots, missing = rb.pick_robots(rb.load_plan(), [ARM1])     # 재포장을 끈 USD 에는 ARM #2 가 없음
    assert robots == {"ARM1_Fanuc700E": ARM1}
    assert missing == ["ARM2_Fanuc700E"]
    monkeypatch.setenv(rb.ROBOTS_ENV, "none")
    assert rb.pick_robots(rb.load_plan(), [ARM1, ARM2]) == ({}, [])


def test_graph_spec_publishes_joint_states_and_clock():
    plan = rb.load_plan()
    nodes, values, links = rb.graph_spec(plan, {"ARM1_Fanuc700E": ARM1, "ARM2_Fanuc700E": ARM2})
    types = dict(nodes)
    assert types["tick"] == "omni.graph.action.OnPlaybackTick"
    assert types["clock"] == "isaacsim.ros2.bridge.ROS2PublishClock"
    assert types["joints_ARM1_Fanuc700E"] == types["joints_ARM2_Fanuc700E"] == "isaacsim.ros2.bridge.ROS2PublishJointState"
    values = dict(values)
    assert values["joints_ARM2_Fanuc700E.inputs:targetPrim"] == ARM2
    assert values["joints_ARM2_Fanuc700E.inputs:nodeNamespace"] == "/ARM2_Fanuc700E"
    assert values["joints_ARM2_Fanuc700E.inputs:topicName"] == "joint_states"
    assert values["clock.inputs:topicName"] == "/clock"
    for node in ("clock", "joints_ARM1_Fanuc700E", "joints_ARM2_Fanuc700E"):
        for source, target in (("tick.outputs:tick", "execIn"), ("context.outputs:context", "context"),
                               ("sim_time.outputs:simulationTime", "timeStamp")):
            assert (source, f"{node}.inputs:{target}") in links
    assert rb.graph_spec(rb.RosPlan("", "/World/Robots", "joint_states", None, ()), {}) == ([], [], [])


def test_camera_info_matches_the_inspection_intrinsics():
    spec = gc.load_spec("cam1")
    info = rb.camera_info(spec)
    fx, fy, cx, cy = gc.intrinsics(spec)
    assert (info["width"], info["height"]) == spec.resolution
    assert info["k"] == pytest.approx([fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0])
    assert info["p"] == pytest.approx([fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
    assert fx == pytest.approx(fy, rel=1e-3)                    # 정사각 픽셀
    assert info["distortion_model"] == "plumb_bob" and info["d"] == [0.0] * 5


def test_camera_info_follows_the_render_size():
    import dataclasses

    spec = gc.load_spec("cam1")
    big = dataclasses.replace(spec, render_resolution=(spec.resolution[0] * 2, spec.resolution[1] * 2))
    fx, fy, cx, cy = gc.intrinsics(spec)
    info = rb.camera_info(big)                                  # 보내는 영상 (렌더 해상도) 의 핀홀
    assert (info["width"], info["height"]) == big.render_size
    assert info["k"] == pytest.approx([2 * fx, 0.0, 2 * cx, 0.0, 2 * fy, 2 * cy, 0.0, 0.0, 1.0])


def test_image_fields_keep_the_bytes():
    rgb = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    fields = rb.image_fields(rgb, "rgb8")
    assert (fields["height"], fields["width"], fields["step"], fields["encoding"]) == (2, 3, 9, "rgb8")
    assert fields["data"].typecode == "B" and fields["data"].tobytes() == rgb.tobytes()
    depth = np.array([[0.5, 1.25], [math.inf, 2.0]], dtype=np.float32)
    fields = rb.image_fields(depth, "32FC1")
    assert (fields["height"], fields["width"], fields["step"]) == (2, 2, 8)
    assert np.array_equal(np.frombuffer(fields["data"].tobytes(), np.float32).reshape(2, 2), depth)
    assert fields["is_bigendian"] == int(sys.byteorder == "big")
    view = np.zeros((4, 6, 3), np.uint8)[:, ::2]                 # 이어지지 않은 배열도 됨
    assert len(rb.image_fields(view, "rgb8")["data"]) == 4 * 3 * 3
    for image, encoding in ((depth, "rgb8"), (rgb, "32FC1"), (np.zeros((0, 3, 3), np.uint8), "rgb8")):
        with pytest.raises(ValueError):
            rb.image_fields(image, encoding)


def test_stamp_parts():
    assert rb.stamp_parts(12.45) == (12, 450000000)
    assert rb.stamp_parts(0.9999999999) == (1, 0)
    assert rb.stamp_parts(-0.1) == (0, 0)


class FakeSender:
    def __init__(self, room=99):
        self.sent, self.room = [], room

    def put(self, camera, stamp, rgb, depth):
        if len(self.sent) >= self.room:
            return False
        self.sent.append((camera, stamp))
        return True


def _bridge(sender):
    bridge = object.__new__(rb.RosBridge)                        # rclpy · 그래프 없이 on_capture 만 봅니다
    bridge.errors, bridge._closed, bridge._sender = [], False, sender
    bridge.cameras = [rb._CameraOut(topics=t) for t in rb.load_plan().cameras]
    bridge._by_name = {cam.name: cam for cam in bridge.cameras}
    return bridge


def _shoot(bridge, drum, shot):
    camera, upstream = shot.camera, shot.upstream
    bridge.on_capture(drum=drum, shot=shot.name, camera=camera, upstream=upstream, stamp=drum + upstream, rgb=None, depth=None)


def test_one_photo_per_position_for_each_drum():
    """드럼마다 검사가 찍는 장면 그대로: cam1 은 0.85 · 0.75 · 0.65 m 에서 한 장씩 (0.75 m 의 외관 · 라벨 장면은 같은 영상), 입구는 한 장."""
    sender = FakeSender()
    bridge = _bridge(sender)
    shots = ins.load_plan().shots
    assert sorted(s.name for s in shots if s.upstream == 0.75) == ["cam1_075", "label_075"]
    for drum in (1, 2):
        for shot in shots:
            _shoot(bridge, drum, shot)
    cam1, entrance = bridge.cameras
    assert [s for s in sender.sent if s[0] == "cam1"] == [("cam1", d + u) for d in (1, 2) for u in (0.85, 0.75, 0.65)]
    assert [s for s in sender.sent if s[0] == "entrance"] == [("entrance", 1.45), ("entrance", 2.45)]
    assert (cam1.sent, cam1.duplicates, entrance.sent, entrance.duplicates) == (6, 2, 2, 0)


def test_full_queue_drops_instead_of_waiting():
    bridge = _bridge(FakeSender(room=1))
    for upstream in (0.85, 0.65):
        _shoot(bridge, 1, SimpleNamespace(name=f"label_{upstream}", camera="cam1", upstream=upstream))
    _shoot(bridge, 1, SimpleNamespace(name="other", camera="cam9", upstream=0.5))      # 보내지 않는 카메라
    cam1 = bridge.cameras[0]
    assert (cam1.sent, cam1.dropped) == (1, 1)
    bridge._closed = True
    _shoot(bridge, 2, SimpleNamespace(name="label_085", camera="cam1", upstream=0.85))
    assert cam1.sent + cam1.dropped == 2                         # 닫은 뒤에는 받지 않음


def _run(script, *args):
    return subprocess.run(["bash", str(FEATURE_DIR / script), *args], capture_output=True, text=True, timeout=30)


def test_intake_line_turns_ros_on_by_default():
    text = (FEATURE_DIR / "intake_line.sh").read_text(encoding="utf-8")
    for line in ('ROS="${INTAKE_ROS:-on}"', 'ROS_DOMAIN="${INTAKE_ROS_DOMAIN_ID:-129}"'):
        assert any(row.startswith(line) for row in text.splitlines()), line
    assert "INTAKE_ROS_CAMERA_HZ" not in text                   # 카메라는 주기 없이 찍은 사진 한 장씩


def test_intake_line_ros_options():
    shown = _run("intake_line.sh", "--help")
    assert shown.returncode == 0
    for option in ("--ros ", "--ros-robots", "--ros-cameras", "--ros-domain", "--no-ros"):
        assert option in shown.stdout
    assert shown.stdout.rstrip().endswith("기록은 scene/artifacts/ 아래에 남습니다.")     # 머리글 전부, set 줄 전까지
    for args in (("--ros", "--ros-domain", "300"), ("--ros-domain", "1x", "--ros"), ("--ros-robots", "ARM 1"),
                 ("--ros-cameras", "cam1;entrance")):
        bad = _run("intake_line.sh", *args)
        assert bad.returncode == 2, args
        assert "오류" in bad.stderr, args
