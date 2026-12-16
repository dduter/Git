"""재포장 공간 상단 RGB-D 카메라: 깊이 -> 점, 드럼 · 오버팩 추정, 공구 회전각, 넣는 자리. Isaac Sim 없이 돕니다."""
from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest

np = pytest.importorskip("numpy")

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.append(str(SCENE_DIR))

from conveyor_diverter import repack_camera as rc  # noqa: E402

BASE_Z, HEIGHT, RIM_R, BAND_R = 0.65, 0.884, 0.2925, 0.3075
NOMINAL = (8.85, 4.00)


def _drum(center, *, crushed=None, lean_deg=0.0, lean_dir_deg=0.0, oval=0.0, step=0.0015):
    """위에서 보이는 드럼 겉면의 점: 윗면 원판, 밴드 고리 2 개. crushed = (각도, 반폭, 내려앉은 양)."""
    xs = np.arange(-BAND_R - step, BAND_R + 2 * step, step)
    gx, gy = np.meshgrid(xs, xs)
    r, a = np.hypot(gx, gy), np.degrees(np.arctan2(gy, gx))
    parts = []
    z = np.full(gx.shape, HEIGHT)
    if crushed is not None:
        angle, half, drop = crushed
        gap = np.abs((a - angle + 180.0) % 360.0 - 180.0)
        z = z - drop * np.clip(1.0 - gap / half, 0.0, 1.0) * np.clip((r - 0.10) / (RIM_R - 0.10), 0.0, 1.0)
    top = r <= RIM_R
    parts.append(np.stack([gx[top], gy[top], z[top]], axis=1))
    for h in (0.30, 0.60):                                          # 밴드: 윗면 밖으로 15 mm 보임
        ring = (r > RIM_R) & (r <= BAND_R)
        parts.append(np.stack([gx[ring], gy[ring], np.full(ring.sum(), h)], axis=1))
    p = np.concatenate(parts)
    if oval:
        p[:, 0] *= 1.0 + oval
        p[:, 1] *= 1.0 - oval
    if lean_deg:                                                    # 밑면 중심을 축으로 통째로 기울임
        t, d = math.radians(lean_deg), math.radians(lean_dir_deg)
        along = p[:, 0] * math.cos(d) + p[:, 1] * math.sin(d)
        across = -p[:, 0] * math.sin(d) + p[:, 1] * math.cos(d)
        along, z = along * math.cos(t) + p[:, 2] * math.sin(t), -along * math.sin(t) + p[:, 2] * math.cos(t)
        p = np.column_stack([along * math.cos(d) - across * math.sin(d), along * math.sin(d) + across * math.cos(d), z])
    return p + np.array([center[0], center[1], BASE_Z])


def _render(spec, clouds, floor_z=BASE_Z, noise=0.0, seed=0):
    """점들을 깊이 영상으로 (화소마다 가장 가까운 점). 빈 화소는 floor_z 의 바닥."""
    w, h = spec.resolution
    depth = np.full((h, w), spec.xyz[2] - floor_z)
    for p in clouds:
        d = spec.xyz[2] - p[:, 2]
        u = np.rint((p[:, 0] - spec.xyz[0]) / d * spec.fx + (w - 1) / 2.0).astype(int)
        v = np.rint((spec.xyz[1] - p[:, 1]) / d * spec.fx + (h - 1) / 2.0).astype(int)
        ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        np.minimum.at(depth, (v[ok], u[ok]), d[ok])
    if noise:
        depth = depth + np.random.default_rng(seed).normal(0.0, noise, depth.shape)
    return depth.astype(np.float32)


@pytest.fixture(scope="module")
def cfg():
    return rc.load_config()


@pytest.fixture(scope="module")
def stand(cfg):
    return cfg.camera(rc.STAND, NOMINAL)


def _estimate(cfg, spec, cloud, noise=0.001):
    points = spec.world_points(_render(spec, [cloud], noise=noise))
    return rc.estimate_drum(points, cfg, NOMINAL, BASE_Z, HEIGHT, RIM_R, BAND_R)


def test_depth_to_world_points_round_trip(stand):
    xyz = (stand.xyz[0] + 0.31, stand.xyz[1] - 0.12, 1.50)
    u, v = stand.pixel(xyz)
    depth = np.zeros((stand.resolution[1], stand.resolution[0]), dtype=np.float32)
    depth[int(round(v)), int(round(u))] = stand.xyz[2] - xyz[2]
    point = stand.world_points(depth)
    assert point.shape == (1, 3)
    assert np.abs(point[0] - np.array(xyz)).max() < 0.003            # 화소 반 개 (1.85 m 아래에서 2.8 mm)
    assert stand.fx == pytest.approx(640.0)                          # 가로 화각 90 도


def test_round_drum_centre_and_footprint(cfg, stand):
    centre = (NOMINAL[0] + 0.034, NOMINAL[1] - 0.021)
    est = _estimate(cfg, stand, _drum(centre))
    assert est.ok, est.reason
    assert math.hypot(est.xy[0] - centre[0], est.xy[1] - centre[1]) < 0.003
    assert est.radius == pytest.approx(RIM_R, abs=0.004) and est.coverage > 0.95
    assert est.rim_z == pytest.approx(BASE_Z + HEIGHT, abs=0.004) and est.tilt_deg < 0.6
    assert est.footprint_radius == pytest.approx(BAND_R, abs=0.005)  # 밴드까지 (위에서는 가려 보이지 않아 더한 값)
    assert est.footprint_source == "rim"
    assert math.hypot(est.footprint_xy[0] - centre[0], est.footprint_xy[1] - centre[1]) < 0.004
    assert not est.bad_deg
    assert rc.choose_tool_yaw(est.bad_deg, cfg.hook_window_deg) == (0.0, 0.0)
    plan = rc.place_plan(est, cfg, 0.347)
    assert plan["shift_mm"] < 4.0 and not plan["tight"] and plan["margin_mm"] == pytest.approx(39.5, abs=6.0)


def test_crushed_rim_turns_the_hooks_away(cfg, stand):
    est = _estimate(cfg, stand, _drum(NOMINAL, crushed=(45.0, 32.0, 0.050)))     # 기본 각의 갈고리 자리(45 도)가 내려앉음
    assert est.ok, est.reason
    angles = [a for a, _ in est.bad_deg]
    assert angles and all(abs((a - 45.0 + 180.0) % 360.0 - 180.0) < 36.0 for a in angles)
    assert rc.choose_tool_yaw(est.bad_deg, cfg.hook_window_deg, default=0.0)[1] == 0.0
    yaw, cost = rc.choose_tool_yaw(est.bad_deg, cfg.hook_window_deg)
    assert cost == 0.0 and abs(yaw) >= 20.0                          # 갈고리 넷 모두 성한 테두리로
    for hook in rc.HOOK_ANGLES_DEG:
        assert all(abs((a - (yaw + hook) + 180.0) % 360.0 - 180.0) > cfg.hook_window_deg for a in angles)
    # 넓게 내려앉은 테두리 (반폭 60 도): 다 피할 수는 없고, 가장 깊은 곳을 밟는 기본 각보다는 덜 밟는 각을 고름
    wide = _estimate(cfg, stand, _drum(NOMINAL, crushed=(45.0, 60.0, 0.055)))
    at_default = sum(w for a, w in wide.bad_deg if abs((a - 45.0 + 180.0) % 360.0 - 180.0) <= cfg.hook_window_deg)
    yaw, cost = rc.choose_tool_yaw(wide.bad_deg, cfg.hook_window_deg)
    assert 0.0 < cost < 0.5 * at_default and abs(yaw) >= 20.0


def test_leaning_drum_is_placed_by_its_footprint(cfg, stand):
    lean_deg, direction = 3.0, 30.0
    est = _estimate(cfg, stand, _drum(NOMINAL, lean_deg=lean_deg, lean_dir_deg=direction))
    assert est.ok, est.reason
    d = (math.cos(math.radians(direction)), math.sin(math.radians(direction)))
    top_shift = math.sin(math.radians(lean_deg)) * HEIGHT             # 윗면이 46 mm 치우침
    assert (est.xy[0] - NOMINAL[0]) * d[0] + (est.xy[1] - NOMINAL[1]) * d[1] == pytest.approx(top_shift, abs=0.006)
    assert est.tilt_deg == pytest.approx(lean_deg, abs=0.6) and est.footprint_source == "rim+tilt"
    # 커튼이 없으면 가운데에서 꺾였다고 보고 어림: 기운 양은 윗면 치우침의 절반쯤
    assert est.lean_xy[0] * d[0] + est.lean_xy[1] * d[1] == pytest.approx(top_shift / 2.0, abs=0.008)
    assert not est.bad_deg                                           # 기운 것만으로는 테두리가 상한 것이 아님
    # 커튼이 아래 몸통(여기서는 밑면 자리)을 쟀으면 그 차이가 기운 양
    assert rc.lean_from_mid(est, NOMINAL)
    assert est.footprint_source == "rim+curtain"
    assert est.lean_xy[0] * d[0] + est.lean_xy[1] * d[1] == pytest.approx(top_shift, abs=0.006)
    assert est.footprint_radius == pytest.approx(BAND_R + top_shift / 2.0, abs=0.008)    # 기운 만큼 발자국이 커짐
    # 갈고리가 테두리를 수평으로 들면 밑면이 기운 쪽으로 옮겨 가므로 (hang) 공구는 그 반대쪽으로 옮깁니다
    assert est.tilt_dir_deg == pytest.approx(direction, abs=8.0)
    assert est.hang_xy[0] * d[0] + est.hang_xy[1] * d[1] == pytest.approx(top_shift, abs=0.010)
    plan = rc.place_plan(est, cfg, 0.347)
    assert plan["leaning"] and plan["shifted"]                        # 위에서 놓아야 함
    assert plan["shift"][0] * d[0] + plan["shift"][1] * d[1] < -0.015
    assert math.hypot(*plan["shift"]) <= cfg.max_place_shift + 1e-9
    assert plan["margin_hand_mm"] > 0.0
    # 공구 회전: 갈고리 (회전각 + 45, 135, ...)가 기운 방향의 +-45 도에
    yaw = rc.tilt_yaw(est.tilt_dir_deg)
    assert -45.0 <= yaw < 45.0
    assert min(abs((yaw + hook - est.tilt_dir_deg + 180.0) % 360.0 - 180.0) for hook in rc.HOOK_ANGLES_DEG) == pytest.approx(45.0, abs=1e-6)
    assert not rc.lean_from_mid(est, (NOMINAL[0] - 0.2, NOMINAL[1]))  # 말이 안 되는 커튼 값은 버림
    # 두 측정의 오차 범위 안이면 기울지 않은 것으로
    straight = _estimate(cfg, stand, _drum(NOMINAL))
    assert rc.lean_from_mid(straight, (NOMINAL[0] + 0.006, NOMINAL[1]), min_lean=cfg.min_lean)
    assert straight.lean_xy == (0.0, 0.0) and straight.footprint_radius == pytest.approx(BAND_R, abs=0.005)


def test_short_drum_is_picked_lower(cfg, stand):
    """좌굴된 드럼: 키가 줄어든 만큼 낮춰 잡습니다. 멀쩡한 드럼은 그대로."""
    whole = _estimate(cfg, stand, _drum(NOMINAL))
    assert abs(whole.short) < 0.004
    plan = rc.place_plan(whole, cfg, 0.347)
    assert plan["lower_m"] == 0.0 and not plan["leaning"] and not plan["shifted"] and plan["shift_mm"] == 0.0
    cloud = _drum(NOMINAL)
    cloud[:, 2] -= 0.055 * (cloud[:, 2] > BASE_Z + 0.7)              # 윗면만 55 mm 내려앉음
    short = _estimate(cfg, stand, cloud)
    assert short.ok, short.reason
    assert short.short == pytest.approx(0.055, abs=0.004)
    assert rc.place_plan(short, cfg, 0.347)["lower_m"] == pytest.approx(0.055 + rc.SHORT_EXTRA_M, abs=0.004)


def test_squashed_drum_reports_a_tight_fit(cfg, stand):
    est = _estimate(cfg, stand, _drum(NOMINAL, oval=0.13))           # 한 축이 +13 %: 밴드가 347 mm
    assert est.ovality > 0.05
    assert est.footprint_radius == pytest.approx(BAND_R * 1.13, abs=0.012)
    assert est.bad_deg                                               # 반지름이 어긋난 구간
    if est.ok:
        assert rc.place_plan(est, cfg, 0.347)["tight"]               # 안벽 347 mm 에 틈이 없음 -> 위에서 놓기


def test_hidden_rim_is_rejected(cfg, stand):
    cloud = _drum(NOMINAL)
    arm = np.stack(np.meshgrid(np.arange(-0.5, 0.5, 0.001), np.arange(-0.02, 0.5, 0.001)), axis=-1).reshape(-1, 2)
    # 위를 덮은 로봇 팔 (높이 2.4 m): 카메라에서 볼 때 드럼 윗면의 반을 가리는 자리 (카메라를 받침 바로 위에서 옮겨 달아도 같게)
    top, eye = BASE_Z + HEIGHT, np.array(stand.xyz)
    arm = np.column_stack([arm[:, 0] + NOMINAL[0], arm[:, 1] + NOMINAL[1], np.full(len(arm), top)])
    arm = eye + (arm - eye) * (eye[2] - 2.4) / (eye[2] - top)
    points = stand.world_points(_render(stand, [cloud, arm]))
    est = rc.estimate_drum(points, cfg, NOMINAL, BASE_Z, HEIGHT, RIM_R, BAND_R)
    assert not est.ok and est.reason                                 # 반쯤 가린 드럼은 쓰지 않음 (커튼으로 넘어감)
    empty = rc.estimate_drum(stand.world_points(_render(stand, [])), cfg, NOMINAL, BASE_Z, HEIGHT, RIM_R)
    assert not empty.ok


def test_overpack_mouth_centre(cfg):
    load = (11.95, 5.20)
    spec = cfg.camera(rc.LOAD, load)
    centre, rim_z, inner, outer = (load[0] - 0.018, load[1] + 0.027), 1.355, 0.347, 0.405
    xs = np.arange(-outer - 0.002, outer + 0.004, 0.0015)
    gx, gy = np.meshgrid(xs, xs)
    r = np.hypot(gx, gy)
    ring = (r >= inner) & (r <= outer)
    flange = np.stack([gx[ring] + centre[0], gy[ring] + centre[1], np.full(ring.sum(), rim_z)], axis=1)
    hole = r < inner
    floor = np.stack([gx[hole] + centre[0], gy[hole] + centre[1], np.full(hole.sum(), 0.413)], axis=1)
    points = spec.world_points(_render(spec, [flange, floor], floor_z=0.25, noise=0.001))
    est = rc.estimate_overpack(points, cfg, load, rim_z, inner)
    assert est.ok, est.reason
    assert math.hypot(est.xy[0] - centre[0], est.xy[1] - centre[1]) < 0.003
    assert est.radius == pytest.approx(inner, abs=0.004)
    # 드럼 높이의 것은 오버팩으로 보지 않음
    assert not rc.estimate_overpack(points, cfg, load, rim_z + 0.2, inner).ok


def test_posed_points_follow_the_camera_pose():
    # 아래를 보는 카메라: 영상 오른쪽 = 세계 -y, 영상 아래 = 세계 -x (ARM #3 손목 카메라가 정지 지점 위에 섰을 때의 방향)
    pose = np.array([[0.0, -1.0, 0.0, 13.4], [-1.0, 0.0, 0.0, 5.2], [0.0, 0.0, -1.0, 2.155], [0.0, 0.0, 0.0, 1.0]])
    depth = np.full((5, 7), 0.8, dtype=np.float32)
    points = rc.posed_points(depth, 100.0, pose).reshape(5, 7, 3)
    assert np.allclose(points[2, 3], (13.4, 5.2, 1.355))                 # 영상 가운데 = 렌즈 바로 아래
    assert np.allclose(points[2, 4], (13.4, 5.2 - 0.008, 1.355))         # 오른쪽 한 화소
    assert np.allclose(points[3, 3], (13.4 - 0.008, 5.2, 1.355))         # 아래 한 화소


def test_posed_points_window_keeps_every_point_of_the_cylinder():
    """bolt_window 로 자른 영상의 점: 덮개 원기둥 (정지 지점에서 lid_radius + max_offset 안, 자리 면 -4 ~ +120 mm) 안의 점은
    영상 전체에서 구한 것과 같고, 가장자리 화소 자리도 같음 (손목 카메라가 기울어 있어도)."""
    tilt = math.radians(8.0)
    R = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]) @ np.array(
        [[1.0, 0.0, 0.0], [0.0, math.cos(tilt), -math.sin(tilt)], [0.0, math.sin(tilt), math.cos(tilt)]])
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = R, (13.45, 5.23, 2.155)
    rng = np.random.default_rng(5)
    depth = (0.80 + rng.uniform(-0.15, 0.6, (400, 640))).astype(np.float32)
    depth[rng.random(depth.shape) < 0.02] = np.inf
    nominal, seat, lid_r, fx = (13.40, 5.20), 1.355, 0.20, 400.0
    window = rc.bolt_window(depth.shape, fx, pose, nominal, seat, lid_r)
    assert window is not None and window != (0, 400, 0, 640)
    full, part = rc.posed_points(depth, fx, pose), rc.posed_points(depth, fx, pose, window=window)
    assert len(part) < len(full)

    def inside(p):
        return p[(np.hypot(p[:, 0] - nominal[0], p[:, 1] - nominal[1]) <= lid_r + 0.10) & (p[:, 2] >= seat - 0.004)
                 & (p[:, 2] <= seat + 0.12)]

    a, b = inside(full), inside(part)
    assert len(a) > 100 and len(a) == len(b)
    assert np.array_equal(a[np.lexsort(a.T)], b[np.lexsort(b.T)])


def test_bolts_located_with_one_side_hidden():
    """덮은 덮개를 위에서 본 점들: 공구가 한쪽 (볼트 하나 포함)을 가려도 볼트 8 개의 자리가 1 mm 안에서 나옵니다."""
    count, bolt_r, lid_r, seat, first = 8, 0.378, 0.40, 1.355, 22.5
    centre, yaw = (13.412, 5.192), 4.0
    grid = np.arange(-0.42, 0.42, 0.0013)
    gx, gy = np.meshgrid(grid, grid)
    r, a = np.hypot(gx, gy), np.degrees(np.arctan2(gy, gx)) % 360.0
    z = np.full(gx.shape, np.nan)
    z[(r >= 0.31) & (r <= lid_r)] = seat + 0.008                         # 덮개 플랜지 윗면
    truth = []
    for k in range(count):
        ang = math.radians(first + yaw + k * 45.0)
        bx, by = bolt_r * math.cos(ang), bolt_r * math.sin(ang)
        truth.append((centre[0] + bx, centre[1] + by))
        z[np.hypot(gx - bx, gy - by) <= 0.012] = seat + 0.040            # 볼트 머리 윗면
    hidden = (a > 140.0) & (a < 200.0)                                   # 공구에 가린 쪽 (3 번 볼트: 22.5 + 4 + 135 = 161.5 도)
    keep = np.isfinite(z) & ~hidden
    rng = np.random.default_rng(3)
    points = np.column_stack([gx[keep] + centre[0], gy[keep] + centre[1], z[keep] + rng.normal(0.0, 0.002, int(keep.sum()))])
    view = rc.locate_bolts(points, (13.40, 5.20), seat, lid_r, bolt_r, count, first, pixel_m=0.0013, head_radius=0.012)
    assert view.ok, view.reason
    assert view.found == 7 and [b["bolt"] for b in view.bolts if b["seen_xy"] is None] == [3]
    assert abs(view.yaw_deg - yaw) < 0.15 and abs(view.plane_z - (seat + 0.008)) < 0.001
    assert max(math.hypot(b["xy"][0] - t[0], b["xy"][1] - t[1]) for b, t in zip(view.bolts, truth)) < 0.001
    few = rc.locate_bolts(points[np.degrees(np.arctan2(points[:, 1] - centre[1], points[:, 0] - centre[0])) % 360.0 < 100.0],
                          (13.40, 5.20), seat, lid_r, bolt_r, count, first, pixel_m=0.0013, head_radius=0.012)
    assert not few.ok and few.reason                                     # 덮개가 조금만 보이면 쓰지 않음 (PhysX 자세로 넘어감)


def test_shared_view_shot_waits_for_other_camera_and_reads_after_warmup(monkeypatch):
    """INTAKE_CAPTURE_VIEWS=shared: 같은 해상도의 카메라끼리 켜 둔 렌더 제품 하나를 차례로 씁니다 (facility/capture_views.py)."""
    from types import SimpleNamespace

    from conveyor_diverter.repack_camera_usd import RepackCamera
    from facility import capture_views as cv

    class Annotator:
        def __init__(self, name):
            self.data = np.zeros((0,), np.uint8)

        def get_data(self, device=None):
            return self.data

    view = cv.SharedView((1280, 720), product=object(), attach=Annotator, aim=lambda path: None, clock=lambda: 0)
    monkeypatch.setenv(cv.MODE_ENV, "shared")
    monkeypatch.setattr(cv, "view", lambda resolution, annotators: (view.want(annotators), view)[1])
    eye = RepackCamera.__new__(RepackCamera)
    eye.cfg = SimpleNamespace(warmup_frames=3, timeout=4.0, depth_noise=0.0, retry=1.0, max_attempts=2)
    eye.available = True
    eye._products, eye._rgb, eye._depth, eye._paths = {}, {}, {}, {}
    eye._pending, eye._tries, eye._jobs, eye._frame = {}, {}, {}, 0
    eye._rng = np.random.default_rng(0)
    eye._add("stand", "/Cam/Stand", (1280, 720))
    assert eye.add_view("load", "/Cam/Load", (1280, 720))
    assert eye._products["stand"] is view and eye._products["load"] is view

    assert eye._shot("stand", 0.0) is None and view.camera == "/Cam/Stand"
    assert eye._shot("load", 0.0) is None and "load" not in eye._pending      # 받침 카메라가 쓰는 중: 기다림
    view.annotators["rgb"].data = np.full((720, 1280, 4), 9, np.uint8)
    view.annotators["distance_to_image_plane"].data = np.full((720, 1280), 1.5, np.float32)
    eye._frame = 2
    assert eye._shot("stand", 0.1) is None                                      # warmup 전
    eye._frame = 3
    shot = eye._shot("stand", 0.1)
    assert shot["rgb"].shape == (720, 1280, 3) and float(shot["depth"][0, 0]) == 1.5
    assert view.owner is None and view.camera == cv.PARK_CAMERA and "stand" not in eye._pending
    assert eye._shot("load", 0.2) is None and view.camera == "/Cam/Load"       # 이제 적재 카메라 차례 (warmup 처음부터)
    eye._frame = 5
    assert eye._shot("load", 0.2) is None
    eye._frame = 6
    assert eye._shot("load", 0.2)["rgb"].shape == (720, 1280, 3)
    eye._shot("stand", 0.3)
    eye.close()
    assert view.owner is None                                                   # 함께 쓰는 렌더 제품은 지우지 않고 놓기만
