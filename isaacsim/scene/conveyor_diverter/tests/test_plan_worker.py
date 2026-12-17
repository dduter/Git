"""경로 계획 계산 프로세스 (plan_worker) · ROS 2 계획 노드와 주고받는 JSON (plan_codec) · Lula URDF (lula_ik). Isaac Sim 없이 돕니다."""
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
ISAACSIM_DIR = SCENE_DIR.parent
for folder in (SCENE_DIR, ISAACSIM_DIR):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

from conveyor_diverter import lula_ik, plan_codec, plan_worker  # noqa: E402
from fanuc_m900ib700e import facility_arm_controller as fac  # noqa: E402

FACILITY = SCENE_DIR / "facility" / "config" / "facility_zones.yaml"


def _planner():
    return fac.DualFanucSafetyPlanner(yaml.safe_load(FACILITY.read_text(encoding="utf-8")))


def _wait(ticket, seconds=60.0):
    end = time.time() + seconds
    while not ticket.done():
        assert time.time() < end, "계산 프로세스의 답이 오지 않음"
        time.sleep(0.01)
    return ticket


def _same(a, b, tol=1e-9):
    assert (a.arm_id, a.task_type, a.release_mode, len(a.segments)) == (b.arm_id, b.task_type, b.release_mode, len(b.segments))
    assert np.allclose(a.pick_xy, b.pick_xy) and np.allclose(a.place_xy, b.place_xy)
    for x, y in zip(a.segments, b.segments):
        assert x.name == y.name and x.is_test_lift_check == y.is_test_lift_check
        assert np.allclose(x.times_sec, y.times_sec, atol=tol) and np.allclose(x.joints_deg, y.joints_deg, atol=tol)


@pytest.fixture
def service():
    out = plan_worker.PlanService(notify=None)
    yield out
    out.close()


def test_worker_matches_main_thread_and_returns_errors(service):
    planner = _planner()
    planner.clean_pickup_xy = (planner.clean_pickup_xy[0] + 0.002, planner.clean_pickup_xy[1] - 0.001)
    kwargs = dict(drum_mass_kg=220.0, pallet_surface_z_m=0.31)
    ticket = _wait(service.submit(planner.plan_arm1_palletize, ("A", 1), kwargs, label="ARM #1"))
    assert ticket.where == "worker" and ticket.compute_s is not None
    _same(ticket.result(), planner.plan_arm1_palletize("A", 1, **kwargs))
    bad = _wait(service.submit(planner.plan_arm1_palletize, ("Z", 0), {}, label="잘못된 등급"))
    with pytest.raises(ValueError):
        bad.result()
    assert service.summary()["worker"] == 2 and service.summary()["errors"] == 1


def test_worker_pythonpath_includes_numpy_and_kit_prebundles(tmp_path):
    fake_kit_py = tmp_path / "isaac" / "kit" / "python" / "bin" / "python3.11"
    fake_kit_py.parent.mkdir(parents=True)
    fake_kit_py.write_text("", encoding="utf-8")
    pre = tmp_path / "isaac" / "extscache" / "omni.kit.pip_archive-0.0.0" / "pip_prebundle"
    pre.mkdir(parents=True)
    pp = plan_worker.PlanService._worker_pythonpath(str(fake_kit_py)).split(":")
    assert str(Path(np.__file__).resolve().parent.parent) in pp
    assert str(pre.resolve()) in pp


def test_worker_off_computes_in_main_thread(monkeypatch):
    monkeypatch.setenv(plan_worker.ENV, "off")
    service = plan_worker.PlanService(notify=None)
    try:
        ticket = service.submit(math.hypot, (3.0, 4.0))
        assert ticket.done() and ticket.where == "local" and ticket.result() == 5.0
        assert service.pid is None
    finally:
        service.close()


def test_plan_json_round_trip():
    planner = _planner()
    plan = planner.plan_arm2_overpack("BYPASS", drum_mass_kg=230.0)
    data = json.loads(json.dumps(plan_codec.encode_result("x:1", plan, compute_s=0.1)))
    assert data["ok"] and data["id"] == "x:1"
    _same(plan_codec.decode_plan(data["plan"], fac), plan, tol=1e-5)
    error = plan_codec.decode_error(json.loads(json.dumps(plan_codec.encode_result("x:2", error=ValueError("없음")))))
    assert isinstance(error, ValueError) and str(error) == "없음"


def test_request_carries_planner_overrides():
    planner = _planner()
    moved = (round(planner.clean_pickup_xy[0] + 0.004, 4), round(planner.clean_pickup_xy[1] - 0.003, 4))
    planner.clean_pickup_xy = moved
    request = json.loads(json.dumps(plan_codec.encode_call(planner.plan_arm1_palletize, ("B", 3), dict(drum_mass_kg=200.0),
                                                           request_id="t:7", label="ARM #1")))
    assert request["method"] == "plan_arm1_palletize" and request["planner"]["clean_pickup_xy"] == list(moved)
    plan = plan_codec.run_request(request, _planner)
    _same(plan, planner.plan_arm1_palletize("B", 3, drum_mass_kg=200.0))
    with pytest.raises(TypeError):
        plan_codec.encode_call(math.hypot, (1.0, 2.0), request_id="t:8")
    assert plan_codec.split_id("abc:12") == ("abc", 12)


class FakeLink:
    """ros_control.SimControlLink 대신: plan/request 를 받아 같은 프로세스에서 계산해 plan/result 로 돌려줌 (노드 흉내)."""

    def __init__(self, listeners=1, answer=True):
        self.listeners_n, self.answer = listeners, answer
        self.sent, self.box = [], []

    def listeners(self, name):
        assert name == "plan/request"
        return self.listeners_n

    def publish(self, name, data):
        assert name == "plan/request"
        request = json.loads(json.dumps(data))
        self.sent.append(request)
        if self.answer:
            try:
                plan, error = plan_codec.run_request(request, _planner), None
            except Exception as exc:
                plan, error = None, exc
            self.box.append(json.loads(json.dumps(plan_codec.encode_result(request["id"], plan, error, 0.05,
                                                                           ik=dict(lula=10, refined=0, fallback=1)))))

    def take(self, name):
        assert name == "plan/result"
        out, self.box = self.box, []
        return out


def test_ros_transport_and_fallbacks():
    service = plan_worker.PlanService(notify=None, start=False)
    try:
        planner = _planner()
        link = FakeLink()
        service.attach_ros(link, timeout_s=0.2)
        ticket = service.submit(planner.plan_arm2_overpack, ("BYPASS",), dict(drum_mass_kg=230.0), label="ARM #2")
        assert ticket.where == "ros" and len(link.sent) == 1
        assert ticket.done()
        _same(ticket.result(), planner.plan_arm2_overpack("BYPASS", drum_mass_kg=230.0), tol=1e-5)
        bad = service.submit(planner.plan_arm1_palletize, ("Z", 0), {}, label="잘못된 등급")
        with pytest.raises(ValueError):
            bad.done() and bad.result()
        assert service.stats["ros"] == 2 and service.stats["ik_lula"] == 20 and service.stats["ik_dls"] == 2
        # 계획기 메서드가 아니면 노드에 보내지 않음 (계산 프로세스 · 여기서는 메인 스레드)
        assert service.submit(math.hypot, (3.0, 4.0)).where == "local"
        # 노드가 없으면 계산 프로세스 쪽으로
        link.listeners_n = 0
        assert service.submit(planner.plan_arm2_overpack, ("BYPASS",), dict(drum_mass_kg=230.0)).where == "local"
        # 노드가 답하지 않으면 시간이 지난 뒤 다시 계산
        link.listeners_n, link.answer = 1, False
        late = service.submit(planner.plan_arm2_overpack, ("BYPASS",), dict(drum_mass_kg=230.0))
        assert late.where == "ros" and not late.done()
        time.sleep(0.25)
        assert late.done() and late.where == "local" and service.stats["ros_timeouts"] == 1
        # 다른 Isaac Sim (다른 토큰) 의 답 · 취소한 요청의 답은 버림
        link.answer = True
        cancelled = service.submit(planner.plan_arm2_overpack, ("BYPASS",), dict(drum_mass_kg=230.0))
        cancelled.cancel()
        link.box.append(dict(id="other:1", ok=False, error="x", error_type="ValueError"))
        service.poll()
        assert not cancelled.done()
    finally:
        service.close()


def test_lula_urdf_follows_the_chain():
    from fanuc_m900ib700e.motion import kinematics as K

    chain = K.load_chain()
    urdf = lula_ik.chain_urdf(chain)
    assert urdf.count('type="revolute"') == len(chain["joints"]) and lula_ik.EE_FRAME in urdf
    assert "cspace: [" + ", ".join(j["name"] for j in chain["joints"]) + "]" in lula_ik.robot_description(chain)
    # URDF 의 관절 자리를 그대로 곱한 정기구학이 K.fk 와 같음 (Lula 가 없어도 확인)
    import xml.etree.ElementTree as ET

    root = ET.fromstring(urdf)

    def origin(joint):
        o = joint.find("origin")
        T = np.eye(4)
        r, p, y = (float(v) for v in o.get("rpy").split())
        Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        T[:3, :3] = Rz @ Ry @ Rx
        T[:3, 3] = [float(v) for v in o.get("xyz").split()]
        return T

    def rot(axis, q):
        c, s = math.cos(q), math.sin(q)
        x, y, z = axis
        return np.array([[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s, 0],
                         [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s, 0],
                         [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c), 0], [0, 0, 0, 1]])

    rng = np.random.default_rng(3)
    for _ in range(20):
        q = {j["name"]: float(rng.uniform(j["lower_deg"], j["upper_deg"])) for j in chain["joints"]}
        T = np.eye(4)
        for joint in root.findall("joint"):
            T = T @ origin(joint)
            if joint.get("type") == "revolute":
                T = T @ rot([float(v) for v in joint.find("axis").get("xyz").split()], math.radians(q[joint.get("name")]))
        assert np.allclose(T, K.fk(chain, q), atol=1e-7)
