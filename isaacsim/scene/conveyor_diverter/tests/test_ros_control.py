"""ROS 2 제어 연결 (ros_control.py) 의 Isaac Sim 없이 도는 부분: 모드 고르기, 설정, 라인 배치, 명령 읽기, 지연 재기."""
import json
from pathlib import Path
import sys

import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from conveyor_diverter import diverter as dv  # noqa: E402
from conveyor_diverter import ros_control as rc  # noqa: E402


@pytest.mark.parametrize("text, parts", [("", ()), ("local", ()), ("ros", rc.PARTS), ("line", ("line",)),
                                         ("line,line", ("line",))])
def test_control_parts(text, parts):
    assert rc.control_parts(text) == parts


@pytest.mark.parametrize("text", ["arm9", "line,arm9", ","])
def test_control_parts_rejects_unknown(text):
    with pytest.raises(ValueError):
        rc.control_parts(text)


def test_config_topics():
    config = rc.load_config()
    assert config.topic("beams") == f"{config.namespace}/beams"
    assert config.command_timeout > 0.0 and config.beams_depth >= 1


@pytest.fixture(scope="module")
def specs():
    return dv.load_specs()


def test_layout_matches_line(specs):
    belts = [dv.MAIN_BELT, dv.OUTFEED_BELT]
    data = rc.layout(specs, belt_names=belts, end_beam=dv.END_BEAM,
                     feed=dict(interval_s=4.0, count=5, first_delay_s=1.0),
                     routing=dict(dose_limit_msvh=2.0, on_no_result="divert", label_divert_on=("MISMATCH",)))
    json.dumps(data)                                    # 그대로 보낼 수 있어야 함
    assert data["version"] == rc.LAYOUT_VERSION
    assert [j["name"] for j in data["junctions"]] == [s.name for s in specs]
    assert data["routes"] == ["straight"] + [s.route for s in specs]
    for j in data["junctions"]:
        assert {"entry", "main_exit", "branch_exit"} <= set(j["beams"])
    if specs[0].end_stop is not None:
        end = data["end_stop"]
        assert end["entry_junction"] == specs[-1].name and end["end_beam"] == dv.END_BEAM
        assert end["stop_time_s"] == specs[0].end_stop.stop_time
    assert data["feed"]["count"] == 5 and data["routing"]["label_divert_on"] == ["MISMATCH"]


def test_beams_payload_round_trip():
    text = rc.beams_payload(7, 1.25, {"Bypass": {"entry": 1, "end": False}})
    assert json.loads(text) == {"seq": 7, "t": 1.25, "beams": {"Bypass": {"entry": True, "end": False}}}


def test_parse_line_cmd():
    cmd = rc.parse_line_cmd(json.dumps(dict(seq=3, belts={"Main": 0.5}, diverters={"Bypass": 40.0})),
                            ["Main", "Outfeed"], {"Bypass": 40.0})
    assert cmd.seq == 3 and cmd.belts == {"Main": 0.5} and cmd.diverters == {"Bypass": 40.0}
    for bad in (dict(seq=-1), dict(seq=1, belts={"Main": 1.5}), dict(seq=1, belts={"Nope": 0.5}),
                dict(seq=1, diverters={"Bypass": 90.0}), dict(seq=True)):
        with pytest.raises(ValueError):
            rc.parse_line_cmd(json.dumps(bad), ["Main"], {"Bypass": 40.0})


def test_parse_line_cmd_parts():
    text = json.dumps(dict(seq=4, belts={}, diverters={}, estop=True,
                           tunnel=dict(belts={"Stand": 0.0, "East": 1.0}, shutter=0.5),
                           lane=dict(belts={"Transfer": 0.25}, door=1.0, mode="out")))
    cmd = rc.parse_line_cmd(text, ["Main"], {"Bypass": 40.0})
    assert cmd.estop and cmd.tunnel == {"belts": {"Stand": 0.0, "East": 1.0}, "shutter": 0.5}
    assert cmd.lane == {"belts": {"Transfer": 0.25}, "door": 1.0, "mode": "out"}
    for bad in (dict(seq=1, estop="yes"), dict(seq=1, tunnel=dict(belts={"Nope": 1.0})),
                dict(seq=1, lane=dict(belts={}, mode="fast"))):
        with pytest.raises(ValueError):
            rc.parse_line_cmd(json.dumps(bad), ["Main"], {"Bypass": 40.0})


def test_beams_payload_extra():
    text = rc.beams_payload(1, 0.5, {}, extra=dict(tunnel=dict(drums=[[1.0, 0.0, 0.0, 2.0]], stand_beam=False, mouth_busy=False)))
    assert json.loads(text)["tunnel"]["drums"] == [[1.0, 0.0, 0.0, 2.0]]


def test_arm3_section():
    from types import SimpleNamespace

    spec = SimpleNamespace(robot_path="/World/Robots/ARM3_P3020", bolt_count=8, order=(0, 4, 2, 6, 1, 5, 3, 7), thread="coarse",
                           pitch=0.004, rpm=240.0, torque=8.0, bolt_timeout=12.0, seated_within=0.002, stop_settle=0.6,
                           give_up=300.0)
    arm3 = json.loads(json.dumps(rc.arm3_section(spec)))["arm3"]
    assert arm3["order"] == [0, 4, 2, 6, 1, 5, 3, 7] and arm3["bolt_count"] == 8 and arm3["give_up_s"] == 300.0
    assert "bolts" in rc.PARTS and rc.EXTRA_IN["bolts"] == ("arm3/job",)


def test_cameras_section_sends_image_topics_and_the_inspection_spec():
    from types import SimpleNamespace

    plan = SimpleNamespace(gate_wait=4.0, vote="any", shape_enabled=True,
                           shots=[SimpleNamespace(name="cam1_075", kind="damage", camera="cam1", upstream=0.75),
                                  SimpleNamespace(name="label_075", kind="label", camera="cam1", upstream=0.75),
                                  SimpleNamespace(name="entrance_045", kind="damage", camera="entrance", upstream=0.45)])
    images = {"cam1": {"rgb": "/intake/cam1/rgb", "depth": "/intake/cam1/depth"},
              "entrance": {"rgb": "/intake/entrance/rgb", "depth": "/intake/entrance/depth"}, "cam9": {"rgb": "/x"}}
    spec = dict(views=[dict(name="cam1_075", camera="cam1", box=[0, 0, 4, 4])], models=["anomalydino"])
    cams = json.loads(json.dumps(rc.cameras_section(plan, inspection=spec, images=images,
                                                    manifest_topic="/intake/sim/manifest")))["cameras"]
    assert cams["cameras"] == ["cam1", "entrance"] and set(cams["images"]) == {"cam1", "entrance"}
    assert cams["inspection"] == spec and cams["manifest_topic"] == "/intake/sim/manifest" and cams["pickup"] is None
    assert "server" not in cams and "manifest" not in cams       # 파일 경로 · 검사 서버 주소는 보내지 않음
    with pytest.raises(ValueError, match="entrance"):
        rc.cameras_section(plan, inspection=spec, images={"cam1": images["cam1"]}, manifest_topic="/m")
    assert {"captures", "manifest"} <= set(rc.EXTRA_OUT["cams"]) and "manifest" in rc.LATCHED_OUT
    assert rc.EXTRA_IMAGES["cams"] == ("cam2/depth",)


def test_repack_v4_lid_and_seal_hold():
    from types import SimpleNamespace

    seal = SimpleNamespace(lid_max_attempts=2, lid_regrasp_tilt_deg=12.0, lid_settle=1.5, give_up=300.0, stop_b=2.4,
                           stop_clear=0.15, drum_block_limits=lambda: dict(skirt_tip_below_seat_m=0.05, pan_below_seat_m=0.026,
                                                                         skirt_clear_radius_m=0.32, band_radius_m=0.29))
    lid = json.loads(json.dumps(rc.lid_section(seal)))
    assert lid["max_attempts"] == 2 and lid["give_up_s"] == 300.0 and lid["drum_block"]["pan_below_seat_m"] == 0.026
    assert "seal" in rc.EXTRA_OUT["repack"]
    cmd = rc.parse_line_cmd(json.dumps(dict(seq=1, belts={}, lane=dict(belts={"LaneExit": 0.0}, mode="hold", seal_hold=True))),
                            ["Main"], {"Bypass": 40.0})
    assert cmd.lane["seal_hold"] is True
    with pytest.raises(ValueError):
        rc.parse_line_cmd(json.dumps(dict(seq=1, lane=dict(belts={}, mode="hold", seal_hold="yes"))), ["Main"], {"Bypass": 40.0})


def test_parse_object_needs_op():
    assert rc.parse_object('{"op": "capture", "drum": 1}', "cam2/request")["drum"] == 1
    for bad in ('{"drum": 1}', "[1]"):
        with pytest.raises(ValueError):
            rc.parse_object(bad, "cam2/request")


def test_parse_route():
    assert rc.parse_route('{"index": 4, "route": "decon", "reasons": ["오염"]}', ["straight", "decon"]) == (4, "decon", ["오염"])
    with pytest.raises(ValueError):
        rc.parse_route('{"index": 4, "route": "elsewhere"}', ["straight", "decon"])


def test_latency_meter():
    meter = rc.LatencyMeter(keep=4)
    for seq in range(1, 6):
        meter.sent(seq, seq * 0.01)
    assert meter.applied(1, 1.0) is None                # 오래돼 버린 순번
    assert meter.applied(5, 0.08) == pytest.approx(0.03)
    assert meter.summary()["samples"] == 1


def test_unit_events_do_not_pass_drum_twice():
    """units 일은 repack_runtime._unit_event 가 drum(드럼 번호)을 직접 넣습니다. 부르는 쪽이 drum= 을 또 넘기면
    dict() 가 TypeError 를 내 그 일이 ROS 2 로 나가지 않습니다 (2026-12-15: lid_ready 가 빠져 덮개 · 체결이 통째로 빠짐)."""
    import ast

    here = Path(__file__).resolve().parents[1]
    calls = []
    for name in ("repack_runtime.py", "lid_seal_runtime.py"):
        for node in ast.walk(ast.parse((here / name).read_text(encoding="utf-8"))):
            if isinstance(node, ast.Call) and getattr(node.func, "attr", None) == "_unit_event":
                calls.append((name, node.lineno, {k.arg for k in node.keywords}))
    assert calls, "_unit_event 를 부르는 곳을 찾지 못함"
    assert [c for c in calls if "drum" in c[2]] == []


def test_plan_topics_belong_to_arm_parts():
    assert "plan/request" in rc.EXTRA_OUT["arm1"] and "plan/request" in rc.EXTRA_OUT["repack"]
    assert "plan/result" in rc.EXTRA_IN["arm1"] and "plan/result" in rc.EXTRA_IN["repack"]
    # 계획 결과에는 op 가 없고 id 가 있음
    assert rc.parse_object(json.dumps(dict(id="abc:1", ok=True)), "plan/result")["id"] == "abc:1"
    with pytest.raises(ValueError):
        rc.parse_object(json.dumps(dict(ok=True)), "plan/result")
    with pytest.raises(ValueError):
        rc.parse_object(json.dumps(dict(id="abc:1")), "arm1/job")


@pytest.mark.parametrize("event", ["decon_entered", "decon_rejoined"])
def test_decon_events_cross_the_sim_ros_publisher_boundary(event):
    sent = []
    link = rc.SimControlLink.__new__(rc.SimControlLink)
    link._send = lambda topic, payload: sent.append((topic, json.loads(payload)))
    link.publish_drum(event, 3, 116.1, decon={"outcome": "pass"})
    assert sent == [("drums", {"event": event, "index": 3, "t": 116.1, "decon": {"outcome": "pass"}})]
