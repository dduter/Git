"""검사 연동의 계획 · 판정 · 통신 (Isaac Sim, torch 없이 실행)."""
import json
from pathlib import Path
import socketserver
import sys
import threading

import numpy as np
import dataclasses

import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import drum_mix, inspection as ins  # noqa: E402
from intake_inspection.inspection_client import InspectionClient, connect  # noqa: E402


@pytest.fixture(scope="module")
def plan():
    return ins.load_plan()


def test_shots_are_taken_in_travel_order_and_all_before_the_gate(plan):
    upstream = [s.upstream for s in plan.shots]
    assert upstream == sorted(upstream, reverse=True)           # 입구에서 먼 것부터
    assert min(upstream) >= 0.20                                # 게이트에 닿기 전에 다 찍음
    assert {s.kind for s in plan.shots} == {"damage", "label"}
    assert len({s.name for s in plan.shots}) == len(plan.shots)


def test_every_camera_has_a_damage_view_and_the_views_lie_inside_the_frame(plan):
    assert {v.camera for v in plan.views} == set(plan.cameras)
    for view in plan.views:
        width, height = plan.cameras[view.camera].resolution
        x0, y0, x1, y1 = view.box
        assert 0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height
        # D455 는 드럼이 화면에 거의 다 들어옴. Cam1 은 라벨 높이를 가까이 봐서 드럼의 가운데 띠(절반쯤)만 들어옴
        assert view.visible > (0.5 if view.camera == "cam1" else 0.9)
        assert (x1 - x0) * (y1 - y0) > 150 * 150
        assert plan.view(view.name) is view


def test_views_too_close_to_the_gate_are_not_used(plan, tmp_path):
    # 판정 지점에서 earliest_decision_margin_m (0.20 m) 보다 가까운 장면은 판정이 늦어 쓰지 않음
    for name, camera in plan.cameras.items():
        gate, up = np.array(camera.gate_xy), np.array(camera.upstream_dir)
        usable = [xy for xy in camera.captures if np.dot(np.array(xy) - gate, up) >= 0.2]
        assert len([v for v in plan.views if v.camera == name]) == len(usable) >= 1
    assert all(v.upstream >= 0.2 for v in plan.views)


def test_label_shots_are_taken_by_cam1_before_the_decision_point(plan):
    # 라벨이 북쪽 면에 있고 Cam1 이 옆에서 봄 (test_gate_camera.py)
    assert all(s.camera == "cam1" and 0.60 <= s.upstream <= 0.90 for s in plan.label_shots)
    assert len(plan.label_shots) == 3


def test_model_override_and_validation():
    assert ins.load_plan(models=["cfm", "anomalydino"]).models == ("cfm", "anomalydino")
    with pytest.raises(ValueError):
        ins.load_plan(models=["yolo"])


def test_threshold_is_above_every_held_out_normal_score(plan):
    scores = [0.20, 0.22, 0.21, 0.25, 0.19]
    limit = ins.threshold(plan, scores)
    assert limit > max(scores)
    assert limit >= np.mean(scores) + plan.threshold_sigma * np.std(scores) - 1e-12
    with pytest.raises(ValueError):
        ins.threshold(plan, [0.2, 0.3])


def test_vote_rules():
    assert ins.vote("any", [False, True, False]) and not ins.vote("any", [False, False])
    assert ins.vote("all", [True, True]) and not ins.vote("all", [True, False])
    assert ins.vote("majority", [True, True, False]) and not ins.vote("majority", [True, False])
    assert not ins.vote("any", [])


def test_one_flagged_view_is_enough_for_a_damaged_verdict(plan):
    names = [v.name for v in plan.views]
    clean = {n: {"anomalydino": False} for n in names}
    assert ins.combine(plan, clean) == (False, [])
    flagged = dict(clean, **{names[-1]: {"anomalydino": True}})
    assert ins.combine(plan, flagged) == (True, [names[-1]])
    assert ins.combine(plan, {}) == (None, [])


def test_gate_decision_combines_shape_contamination_dose_and_label(plan):
    limit = 2.0
    S, B, D = drum_mix.STRAIGHT, drum_mix.BYPASS, drum_mix.DECON
    assert ins.decide(plan, 0.5, limit, False, "PASS") == (S, [])
    route, reasons = ins.decide(plan, 0.5, limit, True, "PASS", ["gate_115"])
    assert route == B and "gate_115" in reasons[0]
    route, reasons = ins.decide(plan, 4.2, limit, False, "PASS")
    assert route == B and "선량" in reasons[0]
    route, reasons = ins.decide(plan, 0.5, limit, False, "MISMATCH")
    assert route == B and "MISMATCH" in reasons[0]
    assert ins.decide(plan, 0.5, limit, False, "RETAKE") == (S, [])           # 못 읽은 라벨은 경로를 바꾸지 않음
    assert ins.decide(plan, 0.5, limit, False, None) == (S, [])
    route, reasons = ins.decide(plan, 0.5, limit, None, "PASS")               # 외형 판정이 안 옴
    assert (route == B) == (plan.on_no_result == "divert")
    # 오염: 파손이 아니면 둘째 분기, 파손이면 첫 분기. 선량이 넘어도 오염이 먼저입니다.
    assert ins.decide(plan, 0.5, limit, False, "PASS", contaminated=True) == (D, ["겉면 오염 검출"])
    assert ins.decide(plan, 4.2, limit, False, "PASS", contaminated=True)[0] == D
    route, reasons = ins.decide(plan, 0.5, limit, True, "PASS", ["gate_115"], contaminated=True)
    assert route == B and len(reasons) == 2
    assert ins.decide(plan, 0.5, limit, False, "PASS", contaminated=None) == (S, [])


def test_gate_decision_matches_the_model_free_rule_when_the_model_is_right(plan):
    mix = drum_mix.load_mix()
    for drum in mix.drums(300):
        expected, _ = mix.decide(drum)
        got, _ = ins.decide(plan, drum.dose_measured_msvh, mix.dose_limit_msvh, drum.damaged, "PASS", contaminated=drum.contaminated)
        assert got == expected


# ---------------------------------------------------------------------------------------- 형상 채널 (파손 / 오염 가르기)
def test_shape_channel_is_configured(plan):
    assert plan.shape_enabled is True
    assert plan.shape_options["model"] == "anomalydino" and plan.shape_name == "shape_anomalydino"
    assert plan.shape_options["backbone"] == plan.model_options["anomalydino"]["backbone"]      # 백본 하나를 함께 씀
    assert plan.shape_options["depth_margin_m"] > 0.0 and plan.shape_options["blur_px"] >= 0.0
    sizes = plan.shape_options["shift_px"]                                                        # 작은 것부터, 정수 목록
    assert sizes == sorted(set(sizes)) and all(isinstance(v, int) and v > 0 for v in sizes)
    assert ins.shape_shifts(plan) == [s for px in sizes for s in ((px, 0), (-px, 0), (0, px), (0, -px))]
    assert plan.shape_options["edge_px"] >= 0
    assert plan.calibration["contamination_probability"] > 0.0                                  # 기준을 만들 때 오염 드럼이 섞임


def test_shape_input_can_differ_per_view(tmp_path):
    # input_by_view: 장면마다 형상 채널 입력 (없는 장면은 input). 모르는 장면 · 입력이면 설정을 읽을 때 멈춤
    import yaml

    cfg = yaml.safe_load(ins.CONFIG.read_text(encoding="utf-8"))
    names = [v.name for v in ins.load_plan().views]
    shape = cfg["contamination"]["shape_model"]

    def plan_with(**changes):
        path = tmp_path / "inspection.yaml"
        path.write_text(yaml.safe_dump(dict(cfg, contamination=dict(cfg["contamination"], shape_model=dict(shape, **changes)))))
        return ins.load_plan(path)

    options = plan_with(input="residual", input_by_view={names[-1]: "depth"}).shape_options
    assert options["input"] == "residual" and options["input_by_view"] == {names[-1]: "depth"}
    assert plan_with(input_by_view={}).shape_options["input_by_view"] == {}
    with pytest.raises(ValueError, match="없는 장면"):
        plan_with(input_by_view={"no_such_view": "depth"})
    with pytest.raises(ValueError, match="input_by_view"):
        plan_with(input_by_view={names[0]: "height"})
    with pytest.raises(ValueError, match="threshold"):
        plan_with(threshold="median")


def test_adopted_reference_settings():
    # 형상 채널 일반화 실험 (2026-12-15) 에서 채택한 기준: 흔들어 모은 영상, Cam1 은 잔차 · 입구는 깊이 회색, 간격 임계값
    plan = ins.load_plan()
    assert plan.shape_options["input"] == "residual" and plan.shape_options["threshold"] == "gap"
    assert plan.shape_options["noise_copies"] == 3 and plan.shape_options["input_by_view"] == {"entrance_045": "depth"}
    assert plan.calibration["jitter"] == {"capture_m": 0.005, "lateral_m": 0.005, "yaw_deg": 3.0}
    assert "variants" not in yaml.safe_load(ins.CONFIG.read_text(encoding="utf-8"))
    assert ins.CALIBRATION_DIR.name == "calibration" and ins.WEIGHTS_DIR.name == "inspection" and ins.LIVE_DIR.name == "live"


def test_stored_shape_options_from_before_the_new_keys_still_match():
    # 새 항목 (input · noise_copies · threshold 등) 이 생기기 전에 만든 기준은 그 항목을 옛 값 (SHAPE_LEGACY) 으로 보고 비교합니다
    current = ins.load_plan().shape_options
    legacy = {k: v for k, v in current.items() if k not in ins.SHAPE_LEGACY}
    assert ins.same_shape_options(legacy, dict(current, **ins.SHAPE_LEGACY))
    assert not ins.same_shape_options(legacy, current)
    assert ins.same_shape_options(dict(current), current)
    assert not ins.same_shape_options(None, current)


def test_shape_channel_follows_the_selected_model():
    # --model subspacead: 색 영상도 형상 채널도 SubspaceAD (학습 없이 도는 모델)
    sub = ins.load_plan(models=["subspacead"])
    assert sub.models == ("subspacead",) and sub.shape_name == "shape_subspacead"
    assert sub.shape_options["backbone"] == sub.model_options["subspacead"]["backbone"]
    assert sub.shape_options["resolution"] == sub.model_options["subspacead"]["resolution"]
    # 여러 개를 고르면 학습 없이 도는 첫 모델, cfm 만 고르면 anomalydino
    assert ins.load_plan(models=["cfm", "subspacead", "anomalydino"]).shape_options["model"] == "subspacead"
    assert ins.load_plan(models=["cfm"]).shape_options["model"] == "anomalydino"
    assert set(ins.SHAPE_MODELS) < set(ins.MODELS) and "cfm" not in ins.SHAPE_MODELS


def test_missing_references_lists_what_has_to_be_fitted():
    ano, sub = ins.load_plan(models=["anomalydino"]), ins.load_plan(models=["subspacead"])
    assert ins.missing_references(ano, None) == ["anomalydino"]
    have = dict(models={"anomalydino": {}}, shape={"anomalydino": {}})
    assert ins.missing_references(ano, have) == []
    assert ins.missing_references(sub, have) == ["subspacead"]
    assert ins.missing_references(ins.load_plan(models=["anomalydino", "subspacead"]), have) == ["subspacead"]
    # 색 영상 기준은 있는데 형상 채널 기준이 없으면 그 모델을 다시 만듦
    assert ins.missing_references(ano, dict(models={"anomalydino": {}})) == ["anomalydino"]
    assert ins.missing_references(ins.load_plan(models=["cfm"]), dict(models={"cfm": {}})) == ["anomalydino"]
    off = dataclasses.replace(ano, shape_enabled=False)
    assert ins.missing_references(off, dict(models={"anomalydino": {}})) == []


def test_judge_tells_damage_from_contamination(plan):
    names = [v.name for v in plan.views]
    quiet = {n: {"anomalydino": False} for n in names}
    loud = dict(quiet, **{names[0]: {"anomalydino": True}})
    flat = {n: False for n in names}
    bent = dict(flat, **{names[-1]: True})
    assert ins.judge(plan, quiet, flat) == dict(damaged=False, contaminated=False, hits=[], stain_hits=[])
    # 색 영상만 이상 = 겉면 오염, 형상이 이상 = 파손 (색 영상이 어떻든)
    assert ins.judge(plan, loud, flat) == dict(damaged=False, contaminated=True, hits=[], stain_hits=[names[0]])
    assert ins.judge(plan, loud, bent) == dict(damaged=True, contaminated=False, hits=[names[-1]], stain_hits=[names[0]])
    assert ins.judge(plan, quiet, bent)["damaged"] is True and ins.judge(plan, quiet, bent)["contaminated"] is False
    # 형상 채널이 없으면 (서버가 쓰지 않음) 색 영상의 이상을 모두 파손으로 봄
    assert ins.judge(plan, loud, None) == dict(damaged=True, contaminated=None, hits=[names[0]], stain_hits=[])
    assert ins.judge(plan, {}, {}) == dict(damaged=None, contaminated=None, hits=[], stain_hits=[])
    off = dataclasses.replace(plan, shape_enabled=False)
    assert ins.judge(off, loud, flat)["damaged"] is True and ins.judge(off, loud, flat)["contaminated"] is None


def test_depth_image_is_brighter_when_closer_and_ignores_holes():
    depth = np.full((40, 60), 1.00, np.float32)
    depth[10:20, 10:20] = 0.95                                                  # 튀어나온 곳
    depth[25:30, 30:40] = 1.04                                                  # 들어간 곳
    depth[5, 5] = 0.0                                                           # 값 없는 픽셀
    depth[:, 55:] = 3.0                                                         # 배경
    image = ins.depth_image(depth, 0.90, 1.10)
    assert image.shape == (40, 60, 3) and image.dtype == np.uint8 and (image[..., 0] == image[..., 2]).all()
    assert image[15, 15, 0] > image[2, 30, 0] > image[27, 35, 0] > image[20, 58, 0] == 0
    assert image[5, 5, 0] == 0                                                  # 흐림 없이는 값 없는 곳이 검게
    step = (1.10 - 0.90) / 255.0
    assert abs(int(image[2, 30, 0]) - round((1.10 - 1.00) / step)) <= 1
    smooth = ins.depth_image(depth, 0.90, 1.10, blur_px=3.0)
    assert abs(int(smooth[5, 5, 0]) - int(smooth[2, 30, 0])) <= 1               # 흐리면 이웃 값으로 메워짐
    assert smooth[20, 59, 0] == 0 and abs(int(smooth[20, 53, 0]) - int(smooth[2, 30, 0])) <= 1     # 배경 바로 옆도 배경과 섞이지 않음


def test_depth_range_comes_from_the_drum_surface(plan):
    mask = np.zeros((200, 160), bool)
    mask[20:180, 20:140] = True
    rng = np.random.default_rng(0)
    depths = []
    for _ in range(4):
        depth = np.full(mask.shape, 2.5, np.float32)
        depth[20:180, 20:140] = np.linspace(0.9, 1.1, 120, dtype=np.float32)[None, :] + rng.normal(0.0, 0.001, (160, 120))
        depth[30, 30] = 0.0
        depths.append(depth)
    lo, hi = ins.depth_range(plan, depths, mask)
    margin = plan.shape_options["depth_margin_m"]
    assert 0.9 - margin - 0.02 < lo < 0.95 - margin + 0.02 and 1.05 + margin - 0.02 < hi < 1.1 + margin + 0.02
    with pytest.raises(ValueError):
        ins.depth_range(plan, [np.zeros(mask.shape, np.float32)], mask)


def test_shifted_moves_the_picture_and_keeps_its_size():
    image = np.zeros((30, 40, 3), np.uint8)
    image[10:20, 10:20] = 200
    moved = ins.shifted(image, 8, 0)
    assert moved.shape == image.shape and moved[15, 23, 0] == 200 and moved[15, 11, 0] == 0
    assert ins.shifted(image, 0, -8)[5, 15, 0] == 200


def test_best_label_prefers_a_reading_that_matches_the_database():
    retake = dict(ok=True, found=True, status="RETAKE", serial=None)
    passed = dict(ok=True, found=True, status="PASS", serial="2026001001")
    mismatch = dict(ok=True, found=True, status="MISMATCH", serial="2026001001")
    assert ins.best_label([retake, passed]) is passed
    assert ins.best_label([mismatch, retake]) is mismatch
    assert ins.best_label([passed, mismatch]) is passed
    assert ins.best_label([None, dict(ok=True, found=False), dict(ok=False, error="x")]) is None


def test_crop_points_agree_with_the_full_frame_point_map(plan):
    from intake_inspection import gate_camera as gc

    view = plan.views[0]
    spec = plan.cameras[view.camera]
    width, height = spec.resolution
    depth = np.random.default_rng(0).uniform(0.5, 3.0, (height, width)).astype(np.float32)
    depth[10:20, 500:520] = 0.0
    full = ins.crop(view, gc.depth_to_points(spec, depth))
    assert np.allclose(ins.crop_points(spec, view, ins.crop(view, depth)), full, atol=1e-5)


def test_depth_mask_finds_the_drum_against_the_empty_belt(plan):
    pytest.importorskip("cv2")
    background = np.full((300, 200), 3.0, np.float32)
    drums = []
    for shift in (0, 1, 2):
        depth = background.copy()
        depth[40:260, 50 + shift:150 + shift] = 1.0
        drums.append(depth)
    mask = ins.depth_mask(plan, drums, background)
    assert mask[150, 100] and not mask[5, 5] and not mask[150, 10]
    grown = plan.mask_grow_px
    assert mask[150, 50 - grown + 2] and not mask[150, 50 - grown - 6]
    with pytest.raises(ValueError):
        ins.depth_mask(plan, [background], background)


class _Echo(socketserver.StreamRequestHandler):
    def handle(self):
        for raw in self.rfile:
            request = json.loads(raw)
            if request.get("op") == "silent":
                continue
            if request.get("op") == "close":
                return
            reply = dict(id=request["id"], ok=True, echo=request.get("op"))
            self.wfile.write((json.dumps(reply) + "\n").encode())
            self.wfile.flush()


@pytest.fixture()
def server():
    class Server(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    with Server(("127.0.0.1", 0), _Echo) as srv:
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        yield srv.server_address
        srv.shutdown()


def test_client_gets_replies_by_request_id(server):
    client = InspectionClient(*server)
    first, second = client.submit(dict(op="damage")), client.submit(dict(op="label"))
    assert client.wait([first, second], 2.0)
    assert client.result(first)["echo"] == "damage" and client.result(second)["echo"] == "label"
    assert client.call(dict(op="hello"), timeout=2.0)["ok"]
    client.forget([first])
    assert client.result(first) is None
    client.close()


def test_client_wait_times_out_and_survives_a_closed_server(server):
    client = InspectionClient(*server)
    silent = client.submit(dict(op="silent"))
    assert not client.wait([silent], 0.1)
    assert client.result(silent) is None
    client.submit(dict(op="close"))
    assert not client.wait([silent], 2.0)                       # 서버가 끊어도 멈춰 있지 않음
    assert client.closed and client.submit(dict(op="damage")) is None
    client.close()


def test_connect_returns_none_without_a_server():
    with socketserver.TCPServer(("127.0.0.1", 0), _Echo) as srv:
        port = srv.server_address[1]
    assert connect("127.0.0.1", port, 0.2) is None


def test_model_spec_is_what_the_ros_camera_node_needs(plan):
    from drum_vision.inspector import Spec, crop_points

    data = json.loads(json.dumps(ins.model_spec(plan)))           # layout 의 cameras.inspection 으로 감
    spec = Spec.from_dict(data)
    assert [v.name for v in spec.views] == [v.name for v in plan.views]
    assert [v.box for v in spec.views] == [tuple(v.box) for v in plan.views]
    assert spec.models == tuple(plan.models) and spec.shape_enabled == plan.shape_enabled
    view = plan.views[0]
    depth = np.full((view.box[3] - view.box[1], view.box[2] - view.box[0]), 2.0, np.float32)
    assert np.allclose(crop_points(spec.intrinsics[view.camera], spec.view(view.name), depth),
                       ins.crop_points(plan.cameras[view.camera], view, depth))


def test_isaac_and_venv_sides_keep_to_the_repo_rules():
    feature = SCENE_DIR / "intake_inspection"
    for name in ("inspection.py", "inspection_client.py", "live_inspection.py", "inspection_models.py", "inspection_fit.py",
                 "inspection_server.py"):
        text = (feature / name).read_text(encoding="utf-8")
        assert "isaacsim.scene" not in text and "nuclear_" not in text and "/home/" not in text, name
    for name in ("inspection.py", "inspection_client.py"):       # 양쪽이 함께 쓰는 부분은 Isaac Sim · torch 없이 import
        text = (feature / name).read_text(encoding="utf-8")
        assert "import omni" not in text and "import torch" not in text and "from pxr" not in text, name
    script = SCENE_DIR / "conveyor_diverter" / "intake_line.sh"
    text = script.read_text(encoding="utf-8")
    assert script.stat().st_mode & 0o111 and "models.sh" in text and "/home/" not in text


def test_shape_inner_mask_drops_the_outline_band_only():
    """형상 채널은 드럼 윤곽선 띠를 빼고 봅니다. 잘라 낸 영역의 가장자리(드럼이 밖으로 이어지는 쪽)는 깎지 않습니다."""
    from drum_vision import depth_shape

    mask = np.zeros((120, 160), bool)
    mask[:, 30:130] = True                                       # 위아래는 잘라 낸 영역 끝까지 드럼
    inner = depth_shape.inner_mask(mask, 20)
    cols = np.where(inner[60])[0]
    assert cols.min() >= 50 and cols.max() <= 109                # 좌우 윤곽선에서 20 px 안쪽만
    assert inner[0, 80] and inner[-1, 80]                        # 위아래 끝은 그대로
    assert np.array_equal(depth_shape.inner_mask(mask, 0), mask)
    assert depth_shape.shape_shifts([4, 2, 2, 0]) == [(2, 0), (-2, 0), (0, 2), (0, -2), (4, 0), (-4, 0), (0, 4), (0, -4)]
    assert depth_shape.shape_shifts(8) == [(8, 0), (-8, 0), (0, 8), (0, -8)]

