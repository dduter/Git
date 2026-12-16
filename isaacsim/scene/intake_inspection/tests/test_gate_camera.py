"""반입 게이트 D455 의 장착 자세와 투영 계산 (Isaac Sim 없이 실행).

    python3 -m pytest -q isaacsim/scene/intake_inspection/tests
"""
import math
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import gate_camera as gc  # noqa: E402

# facility/facility_builder.py 의 스캐너 게이트 기둥: 게이트 중심에서 옆으로 0.64 m, 단면 0.34 (벨트 방향) x 0.16 m
POST_LATERAL, POST_DEPTH, POST_WIDTH = 0.64, 0.34, 0.16
D455_HALF_WIDTH = 0.062


def spec():
    return gc.load_spec()


def test_config_uses_relative_paths_only():
    cfg = yaml.safe_load(gc.CONFIG.read_text(encoding="utf-8"))
    asset = cfg["sensor"]["asset_usd"]
    assert not Path(asset).is_absolute()
    assert asset.startswith("assets/sensors/nvidia_realsense/")
    assert set(cfg["cameras"]) == set(gc.CAMERA_NAMES)
    paths = set()
    for s in gc.load_specs().values():
        assert s.asset_usd.is_relative_to(gc.SCENE_DIR)
        assert s.color_camera_path.startswith(s.prim_path + "/Sensor/")
        paths.add(s.prim_path)
    assert len(paths) == len(gc.CAMERA_NAMES)                    # 카메라마다 다른 prim


def test_gate_and_entrance_come_from_the_facility_config():
    fac = yaml.safe_load(gc.FACILITY_CONFIG.read_text(encoding="utf-8"))
    mainline = fac["conveyors"]["intake_mainline"]
    s = spec()
    assert s.gate_xy == tuple(float(v) for v in mainline["scanner_xy"])
    assert s.belt_z == float(fac["conveyors"]["surface_z_m"])
    to_spawn = np.array(mainline["spawn_xy"], float) - np.array(s.gate_xy)
    assert np.dot(to_spawn / np.linalg.norm(to_spawn), s.upstream_dir) > 0.999


def test_gate_structure_is_moved_downstream_and_lowered():
    fac = yaml.safe_load(gc.FACILITY_CONFIG.read_text(encoding="utf-8"))
    scanner = fac["conveyors"]["intake_mainline"]["scanner_xy"]
    gate = gc.load_gate_structure()
    assert gate.center_xy == pytest.approx((scanner[0] + 0.30, scanner[1]))     # 판정 지점보다 0.30 m 하류
    boxes = {name: (center, size) for name, center, size, _ in gate.boxes}
    assert set(boxes) == {"PostN", "PostS", "Top", "HazardTrim"} and len(gate.source_prims) == 4
    for name, side in (("PostN", 1.0), ("PostS", -1.0)):
        center, size = boxes[name]
        assert center[1] == pytest.approx(scanner[1] + side * POST_LATERAL) and size[:2] == (POST_DEPTH, POST_WIDTH)
        assert center[2] == pytest.approx(size[2] / 2)                          # 바닥에 서 있음
        assert gate.top_bottom_z < size[2] <= gate.top_top_z                    # 상판과 이어짐
    # 시설의 원래 게이트(상판 아래 2.07 m)보다 낮고, 드럼(위 끝 1.53 m)은 그 아래로 지나감
    s = spec()
    assert s.belt_z + s.drum_height + 0.20 < gate.top_bottom_z < 2.07
    assert gate.post_inner > s.drum_radius + 0.2
    assert boxes["HazardTrim"][0][2] > boxes["Top"][0][2]


def test_gate_structure_must_leave_room_for_the_drum(tmp_path):
    cfg = yaml.safe_load(gc.CONFIG.read_text(encoding="utf-8"))
    cfg["gate_structure"]["top_center_height_m"] = 1.70
    cfg["gate_structure"]["post_height_m"] = 1.75
    path = tmp_path / "gate_camera.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    with pytest.raises(ValueError, match="드럼"):
        gc.load_gate_structure(path)


def test_cam1_keeps_the_facility_camera_pose_and_optics_shifted_upstream():
    """게이트 D455 대신 시설의 Cam1: 광학계와 드럼을 보는 상대 자세는 시설 설정 그대로, 보는 지점만 판정 전으로 옮김."""
    s = spec()
    fac = yaml.safe_load(gc.FACILITY_CONFIG.read_text(encoding="utf-8"))["vision_cameras"]["cam_1_intake_scanner"]
    assert s.name == "cam1" and s.body == "camera" and "gate" not in gc.load_specs()
    assert (s.focal_length_mm, s.horizontal_aperture_mm, s.resolution) == (24.0, 20.955, (1920, 1080))
    assert s.vertical_aperture_mm == pytest.approx(20.955 * 1080 / 1920)
    offset = np.array(s.position) - np.array(s.look_at)
    assert np.allclose(offset, np.array(fac["position_xyz"], float) - np.array(fac["look_at_xyz"], float))
    assert (s.position[2], s.look_at[2]) == (fac["position_xyz"][2], fac["look_at_xyz"][2])
    # 시설의 Cam1 은 판정 지점을 지난 드럼을 보지만, 이 라인은 판정 지점 0.75 m 앞의 드럼을 봄
    assert (np.array(fac["look_at_xyz"][:2]) - np.array(s.gate_xy)) @ np.array(s.upstream_dir) < 0.0
    assert (np.array(s.look_at[:2]) - np.array(s.gate_xy)) @ np.array(s.upstream_dir) == pytest.approx(0.75)
    # 벨트 옆(북쪽) 1.2 m, 드럼 · 게이트 기둥과 겹치지 않음
    assert s.position[1] - s.gate_xy[1] == pytest.approx(1.20)
    gate = gc.load_gate_structure()
    assert (np.array(s.position[:2]) - np.array(gate.center_xy)) @ np.array(s.upstream_dir) > POST_DEPTH / 2 + 0.05


def test_sensor_frame_is_orthonormal_and_faces_the_belt_from_the_side():
    s = spec()
    m = gc.sensor_matrix(s)
    rot = m[:3, :3]
    assert np.allclose(rot.T @ rot, np.eye(3), atol=1e-12)
    assert np.isclose(np.linalg.det(rot), 1.0)
    forward, up = rot[:, 0], rot[:, 2]
    assert forward[1] < -0.9                                     # 북쪽에서 벨트(남쪽)를 봄
    assert -0.2 < forward[2] < -0.05                             # 거의 수평 (8 도 아래)
    assert abs(rot[2, 1]) < 1e-12 and up[2] > 0.6                # 영상이 옆으로 기울지 않음
    assert np.allclose(m[:3, 3], s.position)


def test_optical_frame_follows_image_convention():
    s = spec()
    sensor, optical = gc.sensor_matrix(s), gc.optical_matrix(s)
    assert np.allclose(optical[:3, 2], sensor[:3, 0])            # z 앞
    assert np.allclose(optical[:3, 0], -sensor[:3, 1])           # x 오른쪽
    assert np.allclose(optical[:3, 1], -sensor[:3, 2])           # y 아래
    assert np.isclose(np.linalg.det(optical[:3, :3]), 1.0)
    offset = np.linalg.norm(optical[:3, 3] - sensor[:3, 3])
    assert np.isclose(offset, np.linalg.norm(s.color_camera_offset))


def test_intrinsics_match_the_d455_colour_camera_and_cam1():
    for s, fov in ((entrance(), (90.5, 64.9)), (spec(), (47.2, 27.6))):
        fx, fy, cx, cy = gc.intrinsics(s)
        assert abs(fx - fy) / fx < 0.01                          # 정사각 픽셀
        assert (cx, cy) == (s.resolution[0] / 2, s.resolution[1] / 2)
        h_fov, v_fov = gc.field_of_view_deg(s)
        assert abs(h_fov - fov[0]) < 0.5 and abs(v_fov - fov[1]) < 0.5


def test_look_at_projects_to_the_image_centre():
    s = spec()
    pixel, depth = gc.project(s, s.look_at)
    assert depth[0] > 0.5
    # 컬러 카메라가 센서 중심에서 11.5 mm 옆에 있어 몇 픽셀 벗어납니다.
    assert abs(pixel[0, 0] - s.resolution[0] / 2) < 12 and abs(pixel[0, 1] - s.resolution[1] / 2) < 12


def test_cam1_sees_the_label_band_of_the_drum_not_the_whole_drum():
    """Cam1 은 24 mm 렌즈로 라벨 높이를 가까이 봅니다: 드럼 폭은 다 들어오지만 높이는 화면(약 0.6 m)보다 큼."""
    s = spec()
    u0, v0, u1, v1 = gc.drum_pixel_box(s)
    assert 20 < u0 and u1 < s.resolution[0] - 20                 # 폭은 화면 안
    assert v0 < 0 and v1 > s.resolution[1]                       # 위아래는 화면 밖 (드럼 높이 0.884 m)
    _, depth = gc.project(s, gc.drum_facing_point(s))
    assert 0.5 < depth[0] < 1.5
    # 라벨 높이(벨트 위 0.44 m)의 위아래 0.2 m 는 화면 안
    for dz in (-0.2, 0.0, 0.2):
        pixel, _ = gc.project(s, [s.look_at[0], s.look_at[1] + s.drum_body_radius, s.look_at[2] + dz])
        assert 20 < pixel[0, 1] < s.resolution[1] - 20


def test_inspection_point_is_on_the_belt_between_entrance_and_gate():
    s = spec()
    fac = yaml.safe_load(gc.FACILITY_CONFIG.read_text(encoding="utf-8"))
    spawn = np.array(fac["conveyors"]["intake_mainline"]["spawn_xy"], float)
    gate, point = np.array(s.gate_xy), np.array(s.inspection_xy)
    t = float((point - spawn) @ (gate - spawn) / np.dot(gate - spawn, gate - spawn))
    assert 0.0 < t < 1.0
    assert np.allclose(spawn + t * (gate - spawn), point, atol=1e-9)        # 벨트 축 위
    assert np.linalg.norm(gate - point) > s.drum_radius + POST_DEPTH / 2    # 게이트에 들어서기 전


def test_depth_to_points_inverts_project():
    s = spec()
    width, height = s.resolution
    rng = np.random.default_rng(0)
    depth = np.zeros((height, width), np.float32)
    samples = [(int(rng.integers(0, height)), int(rng.integers(0, width)), float(rng.uniform(0.5, 3.0))) for _ in range(50)]
    for v, u, z in samples:
        depth[v, u] = z
    depth[0, 0], depth[1, 1] = np.inf, np.nan                    # 값이 없는 픽셀
    xyz = gc.depth_to_points(s, depth)
    assert xyz.shape == (height, width, 3) and xyz.dtype == np.float32
    assert not xyz[0, 0].any() and not xyz[1, 1].any() and not xyz[5, 5].any()
    optical = gc.optical_matrix(s)
    for v, u, z in samples:
        world = optical @ np.array([*xyz[v, u], 1.0])
        pixel, plane = gc.project(s, world[:3])
        assert abs(plane[0] - z) < 1e-4
        assert abs(pixel[0, 0] - (u + 0.5)) < 1e-2 and abs(pixel[0, 1] - (v + 0.5)) < 1e-2


def test_drum_outline_stands_on_the_belt():
    s = spec()
    outline = gc.drum_outline(s)
    assert np.isclose(outline[:, 2].min(), s.belt_z)
    assert np.isclose(outline[:, 2].max(), s.belt_z + s.drum_height)
    radius = np.hypot(outline[:, 0] - s.inspection_xy[0], outline[:, 1] - s.inspection_xy[1])
    assert np.allclose(radius, s.drum_radius)


def test_isaacsim_and_scene_stay_namespace_free():
    # isaacsim/ 과 isaacsim/scene/ 에 __init__.py 가 생기면 Isaac Sim 의 isaacsim 패키지를 가립니다.
    assert not (SCENE_DIR / "__init__.py").exists()
    assert not (SCENE_DIR.parent / "__init__.py").exists()


# ---------------------------------------------------------------------------- 입구 위 카메라, 두 대의 범위
# facility/facility_builder.py 의 서쪽 벽: 안쪽 면 x = 0.8, 위 끝 z = 1.85, 테두리는 z 1.96 까지.
# [한글] 반입 개구부 y 범위는 facility_zones.yaml 의 intake_mainline.tunnel_rect_xy 에서 읽는다 (북쪽 4 m 확장으로 19.30~20.70 -> 23.30~24.70)
def _opening_y():
    import yaml as _yaml
    _fz = Path(__file__).resolve().parents[2] / "facility" / "config" / "facility_zones.yaml"
    _rect = _yaml.safe_load(_fz.read_text(encoding="utf-8"))["conveyors"]["intake_mainline"]["tunnel_rect_xy"]
    return (float(_rect[1]), float(_rect[3]))


WALL_INNER_X, OPENING_Y, OPENING_TOP_Z, PORTAL_TRIM_TOP_Z = 0.8, _opening_y(), 1.85, 1.96


def entrance():
    return gc.load_spec("entrance")


def test_unknown_camera_name_is_rejected():
    with pytest.raises(KeyError):
        gc.load_spec("ceiling")


def test_entrance_camera_is_on_the_wall_above_the_opening_and_looks_downstream():
    e, g = entrance(), spec()
    x, y, z = e.position
    assert 0.05 < x - WALL_INNER_X <= 0.15                             # 벽에서 받침 길이만큼 나옴
    assert g.gate_xy[0] - e.surface_upstream == pytest.approx(WALL_INNER_X)     # 받침은 벽 안쪽 면에 고정
    assert z > PORTAL_TRIM_TOP_Z + 0.05                                # 개구부 테두리 위
    assert abs(y - e.gate_xy[1]) < 1e-9 and OPENING_Y[0] < y < OPENING_Y[1]    # 개구부 위 가운데 (벨트 축 위)
    assert z > e.belt_z + e.drum_height + 0.3                          # 지나가는 드럼 위
    forward = gc.sensor_matrix(e)[:3, 0]
    assert forward @ np.array([*e.upstream_dir, 0.0]) < -0.3           # 나가는 쪽을 봄
    assert forward[2] < -0.3                                           # 내려다봄
    # Cam1 은 벨트 옆(북쪽)에서 봄: 입구 카메라와는 다른 쪽
    assert g.position[1] - e.position[1] > 1.0


def test_entrance_camera_sees_the_whole_drum_at_every_capture_position():
    e = entrance()
    width, height = e.resolution
    assert len(e.captures) == 1                                        # 0.45 m 앞에서 한 번 (보는 지점 0.25 m 와는 다른 자리)
    assert np.hypot(*(np.array(e.captures[0]) - e.inspection_xy)) == pytest.approx(0.20, abs=1e-6)
    for xy in e.captures:
        u0, v0, u1, v1 = gc.drum_pixel_box(e, xy)
        assert 0 <= u0 < u1 <= width and 0 <= v0 < v1 <= height, (xy, u0, v0, u1, v1)
        assert abs(xy[1] - e.gate_xy[1]) < 1e-9                        # 벨트 축 위
    # 덮개가 보임: 드럼 윗면 중심에서 카메라가 위쪽에 있음
    top = np.array([*e.inspection_xy, e.belt_z + e.drum_height])
    assert (gc.optical_matrix(e)[:3, 3] - top)[2] > 0.4


def test_two_cameras_see_the_drum_from_different_sides():
    g, e = spec(), entrance()
    a, b = gc.camera_azimuth_deg(g), gc.camera_azimuth_deg(e)
    assert 60.0 < a < 90.0                                       # Cam1: 북쪽 (약간 하류)
    assert abs((a - b + 180.0) % 360.0 - 180.0) > 90.0           # 입구 카메라(뒤)와 90 도 넘게 벌어짐


def test_side_incidence_is_small_facing_the_camera_and_blind_behind():
    g = spec()
    facing = gc.camera_azimuth_deg(g)
    angles = gc.side_incidence_deg(g, [facing, facing + 40.0, facing + 180.0], heights=(g.look_at[2] - g.belt_z,))
    assert angles[0] < 15.0                                            # 라벨 높이를 거의 정면으로 봄
    assert angles[0] < angles[1] < 75.0
    assert angles[2] == 180.0                                          # 뒤는 안 보임


def test_cam1_adds_the_north_side_at_label_height_only():
    """Cam1 은 드럼 높이 전체를 보지 못합니다: 옆면 전체 높이로 따지면 입구 카메라가 보는 범위만 남습니다."""
    g, e = spec(), entrance()
    az, full = gc.side_coverage([g])
    assert gc.blind_ranges(az, full) == [(0.0, 360.0)]                 # 전체 높이(0.15 ~ 0.75 m)로는 안 보임
    band = gc.side_incidence_deg(g, az, heights=(0.30, 0.44, 0.58))    # 라벨 높이 ± 0.14 m
    seen = az[band < 80.0]
    assert len(seen) * 2.0 > 120.0 and 90.0 in seen                    # 북쪽 면 120 도 넘게
    _, two = gc.side_coverage([g, e])
    blind_two = sum((b - a) % 360.0 for a, b in gc.blind_ranges(az, two))
    assert 270.0 < blind_two < 285.0                                   # 전체 높이를 보는 것은 입구 카메라(뒤쪽 84 도)뿐


def test_blind_ranges_wraps_around_zero():
    az = np.arange(0.0, 360.0, 10.0)
    inc = np.where((az >= 340.0) | (az < 30.0), 90.0, 10.0)
    assert gc.blind_ranges(az, inc) == [(340.0, 30.0)]
    assert gc.blind_ranges(az, np.full(len(az), 10.0)) == []
    assert gc.blind_ranges(az, np.full(len(az), 90.0)) == [(0.0, 360.0)]


# ---------------------------------------------------------------------------------------- 받침
def _box_corners(matrix, center, size):
    local = np.array([[center[0] + sx * size[0] / 2, center[1] + sy * size[1] / 2, center[2] + sz * size[2] / 2, 1.0]
                      for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return (np.asarray(matrix) @ local.T).T[:, :3]


@pytest.mark.parametrize("name", ["entrance"])                     # D455 만 (cam1 은 받침 없이 기둥에 얹은 시설 카메라)
def test_camera_body_is_clear_of_the_mounting_surface(name):
    s = gc.load_spec(name)
    # 본체 상자는 에셋 mesh 범위(폭 124 x 높이 29 x 깊이 26 mm)이고 앞 유리가 센서 원점
    assert s.body_max[0] == 0.0 and s.body_min[0] == pytest.approx(-0.026)
    assert gc.surface_distance(s, gc.body_corners(s)).min() > 0.03          # 기둥 · 벽에 묻히지 않음
    assert gc.surface_distance(s, [s.position])[0] > 0.05


@pytest.mark.parametrize("name", ["entrance"])
def test_bracket_reaches_from_the_surface_to_the_camera_back_without_overlap(name):
    s = gc.load_spec(name)
    parts = gc.bracket_parts(s)
    m, inv = gc.sensor_matrix(s), np.linalg.inv(gc.sensor_matrix(s))
    plate, arm, ball, stem, cradle = (parts[k] for k in ("plate", "arm", "ball", "stem", "cradle"))

    # 판: 한 면이 고정면에 닿고 그 밖으로 두께만큼 나옴
    yaw = math.radians(plate["yaw_deg"])
    plate_m = np.eye(4)
    plate_m[:3, 0], plate_m[:3, 1], plate_m[:3, 3] = (math.cos(yaw), math.sin(yaw), 0), (-math.sin(yaw), math.cos(yaw), 0), plate["center"]
    d = gc.surface_distance(s, _box_corners(plate_m, (0, 0, 0), plate["size"]))
    assert d.min() == pytest.approx(0.0, abs=1e-9) and d.max() == pytest.approx(plate["size"][0])

    # 봉: 판의 바깥 면에서 볼 중심까지, 면에 수직
    assert gc.surface_distance(s, [arm["start"]])[0] == pytest.approx(plate["size"][0])
    assert np.allclose(arm["end"], ball["center"]) and np.allclose(stem["start"], ball["center"])
    axis = np.subtract(arm["end"], arm["start"])
    assert abs(axis[2]) < 1e-9 and abs(axis[:2] @ np.array([-s.upstream_dir[1], s.upstream_dir[0]])) < 1e-9
    assert np.linalg.norm(axis) > 0.02
    # 볼은 면과 떨어져 있고 카메라 뒤 축 위에 있음
    assert gc.surface_distance(s, [ball["center"]])[0] > ball["radius"] + plate["size"][0]
    ball_local = (inv @ np.array([*ball["center"], 1.0]))[:3]
    assert ball_local[0] < s.body_min[0] - cradle["size"][0] - ball["radius"] + 0.006      # 받이 뒤 (볼이 받이에 살짝 물림)
    assert abs(ball_local[1]) < 1e-9 and abs(ball_local[2]) < 1e-9

    # 받이: 앞면이 본체 뒷면에 닿고 본체 속으로 들어가지 않음, 본체 폭 · 높이를 넘지 않음
    corners = (inv @ np.c_[_box_corners(cradle["matrix"], cradle["center"], cradle["size"]), np.ones(8)].T).T[:, :3]
    assert corners[:, 0].max() == pytest.approx(s.body_min[0]) and corners[:, 0].min() == pytest.approx(s.body_min[0] - cradle["size"][0])
    assert corners[:, 1].min() > s.body_min[1] and corners[:, 1].max() < s.body_max[1]
    assert corners[:, 2].min() > s.body_min[2] and corners[:, 2].max() < s.body_max[2]
    stem_end = (inv @ np.array([*stem["end"], 1.0]))[:3]
    assert stem_end[0] == pytest.approx(s.body_min[0] - cradle["size"][0])

    # 본체 상자 안에 들어가는 받침 부품이 없음: 봉 위의 점들을 센서 좌표로 옮겨 확인
    for part in (arm, stem):
        for u in np.linspace(0.0, 1.0, 21):
            point = (inv @ np.array([*(np.array(part["start"]) * (1 - u) + np.array(part["end"]) * u), 1.0]))[:3]
            assert point[0] < s.body_min[0] + 1e-9

    # 받침은 화면에 들어오지 않음 (모두 카메라 뒤)
    for point in (plate["center"], ball["center"], arm["start"]):
        _, depth = gc.project(s, [point])
        assert depth[0] < 0.0


def test_bracket_plate_sits_on_the_wall_above_the_trim():
    e = entrance()
    plate = gc.bracket_parts(e)["plate"]
    assert plate["center"][2] - plate["size"][2] / 2 > PORTAL_TRIM_TOP_Z + 0.05           # 개구부 테두리 위의 벽
    assert OPENING_Y[0] < plate["center"][1] - plate["size"][1] / 2 and plate["center"][1] + plate["size"][1] / 2 < OPENING_Y[1]


def test_d455_resolution_can_be_overridden_and_cam1_keeps_its_own(tmp_path):
    specs = gc.load_specs()
    assert specs["entrance"].resolution == (1280, 800) and specs["cam1"].resolution == (1920, 1080)
    cfg = yaml.safe_load(gc.CONFIG.read_text(encoding="utf-8"))
    cfg["cameras"]["entrance"]["resolution"] = [960, 600]        # 카메라 하나만 낮추기 (같은 16:10 이어야 함)
    path = tmp_path / "gate_camera.yaml"
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    low = gc.load_spec("entrance", path)
    assert low.resolution == (960, 600) and gc.load_spec("cam1", path).resolution == (1920, 1080)
    assert gc.field_of_view_deg(low) == gc.field_of_view_deg(specs["entrance"])
    fx, fy, cx, cy = gc.intrinsics(low)
    assert abs(fx - fy) / fx < 0.01 and (cx, cy) == (480.0, 300.0)


def _label_width_px(gate, upstream, face_deg):
    """라벨(폭 0.18 m)이 드럼의 face_deg 방위 면에 있을 때 화면에 찍히는 폭 (px) 과 화면 안에 다 들어오는지."""
    center = np.array(gate.gate_xy) + np.array(gate.upstream_dir) * upstream
    radius = gate.drum_body_radius
    half = 0.09 / radius
    z = gate.belt_z + 0.44
    face = math.radians(face_deg)
    edges = [(center[0] + radius * math.cos(face + a), center[1] + radius * math.sin(face + a), z) for a in (-half, half)]
    pixels, depth = gc.project(gate, edges)
    width, height = gate.resolution
    inside = bool((depth > 0).all() and (pixels[:, 0] >= 0).all() and (pixels[:, 0] < width).all()
                  and (pixels[:, 1] >= 0).all() and (pixels[:, 1] < height).all())
    return float(np.linalg.norm(pixels[0] - pixels[1])), inside


def test_label_width_at_cam1():
    cam = gc.load_spec("cam1")
    # 라벨이 북쪽(Cam1 쪽)을 보고, Cam1 은 1.25 m 옆에서 24 mm 렌즈로 봄: 360 ~ 395 px (위에서 내려다볼 때는 120 ~ 150 px)
    widths = {u: _label_width_px(cam, u, 90.0) for u in (0.85, 0.75, 0.65)}
    assert all(340.0 < widths[u][0] < 410.0 and widths[u][1] for u in widths)
    # 라벨이 진행 방향(+X)을 보면 옆에서는 스치듯 보여 폭이 절반도 안 됨
    assert _label_width_px(cam, 0.75, 0.0)[0] < 0.5 * widths[0.75][0]


def test_label_shots_see_the_label_for_the_configured_drum_direction():
    from intake_inspection import drum_mix, inspection as ins

    plan, mix = ins.load_plan(), drum_mix.load_mix()
    assert mix.drum_yaw_deg == 90.0                               # 라벨이 북쪽(Cam1 쪽)을 보고 나옴 (시설 실행기와 같음)
    assert tuple(plan.cameras["cam1"].upstream_dir) == (-1.0, 0.0)
    for shot in plan.label_shots:
        width, inside = _label_width_px(plan.cameras[shot.camera], shot.upstream, mix.drum_yaw_deg)
        assert inside and width > 280.0, shot.name


def test_simple_body_is_the_default_and_other_values_are_rejected(tmp_path):
    assert gc.load_spec("entrance").body == "simple" and gc.load_spec("cam1").body == "camera"
    cfg = yaml.safe_load(gc.CONFIG.read_text(encoding="utf-8"))
    cfg["sensor"]["body"] = "box"
    bad = tmp_path / "gate_camera.yaml"
    bad.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    with pytest.raises(ValueError):
        gc.load_spec("entrance", bad)
    cfg["sensor"]["body"] = "asset"
    cfg["cameras"]["entrance"]["resolution"] = [960, 540]            # 16:10 이 아니면 화각이 달라짐
    bad.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    with pytest.raises(ValueError):
        gc.load_spec("entrance", bad)


def test_inspection_lights_stay_out_of_view_and_glare():
    """검사 조명: 두 카메라의 화면 밖이고, 둥근 옆면 · 덮개의 정반사가 카메라에 오지 않는 자리."""
    import numpy as np

    _, lights = gc.load_lighting()
    assert {light.name for light in lights} == {"overhead", "cam1_key"}
    specs = gc.load_specs()
    for light in lights:
        assert abs(np.linalg.norm(light.aim) - 1.0) < 1e-9 and abs(np.dot(light.aim, light.along)) < 1e-9
        for spec in specs.values():                                    # 조명 중심이 화면 밖 (뒤쪽이거나 투영이 영상 밖)
            uv, depth = gc.project(spec, np.array([light.position]))
            w, h = spec.resolution
            assert depth[0] <= 0.0 or not (0 <= uv[0][0] < w and 0 <= uv[0][1] < h), (light.name, spec.name)
    key = next(light for light in lights if light.name == "cam1_key")
    cam1 = specs["cam1"]
    lower_edge = key.position[2] - abs(np.cross(-np.array(key.aim), key.along)[2]) * key.size[1] / 2.0
    drum_top = cam1.belt_z + cam1.drum_height
    # 세로 원통 옆면의 정반사가 카메라에 오는 높이: 카메라와 조명 높이를 각자 옆면까지의 거리로 나눈 점 (드럼 위 끝보다 높아야 함)
    d_cam = np.hypot(cam1.position[0] - cam1.captures[0][0], cam1.position[1] - cam1.captures[0][1]) - cam1.drum_radius
    d_key = np.hypot(key.position[0] - cam1.captures[0][0], key.position[1] - cam1.captures[0][1]) - cam1.drum_radius
    glint = cam1.position[2] + (lower_edge - cam1.position[2]) * d_cam / (d_cam + d_key)
    assert glint > drum_top
