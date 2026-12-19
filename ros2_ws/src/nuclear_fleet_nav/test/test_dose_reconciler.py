"""이웃 드럼 선량 보정: 이상 이웃이 있어도 정차 위치가 멀어질 때 추정 오차가 커지지 않는지 확인합니다."""

from __future__ import annotations

import copy
from pathlib import Path
import random
import statistics

import yaml

from nuclear_fleet_nav import pallet_inspection as P

PKG = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load((PKG / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
SPECS = yaml.safe_load((PKG / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))


def _world(overrides=None):
    cfg = copy.deepcopy(CFG)
    cfg["storage_zones"]["A"]["drum_dose_overrides_msvh"] = dict(overrides or {})
    cfg["storage_zones"]["B"]["drum_dose_overrides_msvh"] = {}
    return cfg


def _ambient(cfg, x, y, z):
    walls = P._storage_shielding_walls(cfg)
    total = P.STORAGE_BG_DOSE_MSVH
    for s in P.storage_radiation_sources(cfg, apply_overrides=True):
        sx, sy, sz = s["xyz"]
        r2 = max((x - sx) ** 2 + (y - sy) ** 2 + (z - sz) ** 2, P.STORAGE_MIN_RADIUS_M ** 2)
        total += s["strength"] * P._wall_attenuation(x, y, sx, sy, walls) / r2
    return total


def _run(cfg, off, *, reconcile, reverse=False):
    """모든 정차 위치를 한 번 돌며 보고 시점의 전면 최대 선량 상대 오차를 냅니다."""
    truth = {s["serial"]: s["surface_dose_msvh"] for s in P.storage_radiation_sources(cfg, apply_overrides=True)}
    views = P.build_viewpoints(cfg)
    views = list(reversed(views)) if reverse else views
    rec = P.DoseReconciler() if reconcile else None
    errs = []
    for v in views:
        away = 1.0 if v.stand_xy[1] > v.look_at[1] else -1.0
        px, py = v.stand_xy[0], v.stand_xy[1] + away * off
        lo, hi = _ambient(cfg, px, py, P.STORAGE_SENSOR_Z_M), _ambient(cfg, px, py, P.STORAGE_UPPER_SENSOR_Z_M)
        nb = None
        if rec is not None:
            rec.add(v, lo, upper_dose_msvh=hi, sensor_xy=(px, py))
            rec.resolve(cfg, SPECS)
            nb = rec.neighbor_doses()
        res = P.estimate_viewpoint_dose(v, lo, cfg, SPECS, sensor_xy=(px, py), upper_dose_msvh=hi, neighbor_doses_msvh=nb)
        front = [truth[d.serial] for d in v.drums if d.serial in truth]
        if front:
            errs.append(abs(res["estimated_surface_dose_msvh"] - max(front)) / max(max(front), 0.05))
    return statistics.mean(errs), max(errs)


ANOMALY = {"2026100011": 1.25}


def test_neighbor_correction_removes_distance_growth_of_error():
    cfg = _world(ANOMALY)
    base_far, _ = _run(cfg, 3.0, reconcile=False)
    fix_near, _ = _run(cfg, 0.0, reconcile=True)
    fix_far, fix_far_max = _run(cfg, 3.0, reconcile=True)
    assert base_far > 0.18                       # 보정 없으면 3 m 에서 크게 틀린다 (재현)
    assert fix_far < 0.5 * base_far              # 보정하면 절반 이하
    assert abs(fix_far - fix_near) < 0.05        # 거리가 달라도 오차가 거의 같다
    assert fix_far_max < 0.5


def test_neighbor_correction_does_not_hurt_when_all_drums_nominal():
    cfg = _world({})
    for off in (0.0, 3.0):
        plain, _ = _run(cfg, off, reconcile=False)
        fixed, _ = _run(cfg, off, reconcile=True)
        assert fixed <= plain + 0.02


def test_reverse_visit_order_is_never_worse_than_nominal_assumption():
    # 이상 드럼 정차 위치를 마지막에 가면 앞서 보고한 위치는 이상을 모르므로 보정 효과가 제한된다 (그래도 나빠지지 않아야 한다)
    cfg = _world(ANOMALY)
    for off in (0.0, 0.5, 1.0, 2.0):
        plain, _ = _run(cfg, off, reconcile=False, reverse=True)
        fixed, _ = _run(cfg, off, reconcile=True, reverse=True)
        assert fixed <= plain + 0.02


def test_reconciler_expires_old_measurements_and_resets():
    cfg = _world(ANOMALY)
    now = [0.0]
    rec = P.DoseReconciler(ttl_sec=60.0, clock=lambda: now[0])
    v = P.build_viewpoints(cfg)[0]
    rec.add(v, 0.5, sensor_xy=v.stand_xy)
    assert rec.resolve(cfg)
    now[0] = 120.0
    assert rec.resolve(cfg) == {}
    rec.add(v, 0.5, sensor_xy=v.stand_xy)
    rec.reset()
    assert rec.neighbor_doses() == {}


def test_default_call_unchanged_without_neighbor_doses():
    cfg = _world(ANOMALY)
    v = P.build_viewpoints(cfg)[0]
    a = P.estimate_viewpoint_dose(v, 0.9, cfg, SPECS, sensor_xy=v.stand_xy)
    b = P.estimate_viewpoint_dose(v, 0.9, cfg, SPECS, sensor_xy=v.stand_xy, neighbor_doses_msvh={})
    assert a["estimated_surface_dose_msvh"] == b["estimated_surface_dose_msvh"] and a["neighbor_corrected"] is False


# ── 수정 보고 ──

def _reverse_run_with_reports(cfg, off):
    views = list(reversed(P.build_viewpoints(cfg)))
    rec = P.DoseReconciler()
    log = []
    for v in views:
        away = 1.0 if v.stand_xy[1] > v.look_at[1] else -1.0
        px, py = v.stand_xy[0], v.stand_xy[1] + away * off
        lo, hi = _ambient(cfg, px, py, P.STORAGE_SENSOR_Z_M), _ambient(cfg, px, py, P.STORAGE_UPPER_SENSOR_Z_M)
        rec.add(v, lo, upper_dose_msvh=hi, sensor_xy=(px, py))
        rec.resolve(cfg, SPECS)
        dc = P.estimate_viewpoint_dose(v, lo, cfg, SPECS, sensor_xy=(px, py), upper_dose_msvh=hi,
                                       neighbor_doses_msvh=rec.neighbor_doses())
        rec.record_report(v.vid, dc)
        log.append((v, dc, rec.revisions(cfg, SPECS, exclude=v.vid)))
    return log


def test_revisions_mostly_move_earlier_reports_toward_the_truth():
    """이상 드럼 1~2개 · 정차 위치 순서를 무작위로 두고 수정 보고가 대부분 실제에 가까워지는지 봅니다."""
    base = _world({})
    serials = [x["serial"] for x in P.storage_radiation_sources(base) if x["zone"] == "A"]
    rng = random.Random(1)
    improved = total = 0
    for _ in range(40):
        ov = {rng.choice(serials): round(rng.uniform(1.0, 3.0), 2) for _ in range(rng.choice([1, 2]))}
        cfg = _world(ov)
        truth = {x["serial"]: x["surface_dose_msvh"] for x in P.storage_radiation_sources(cfg)}
        views = P.build_viewpoints(cfg)
        rng.shuffle(views)
        rec = P.DoseReconciler()
        for v in views:
            away = 1.0 if v.stand_xy[1] > v.look_at[1] else -1.0
            px, py = v.stand_xy[0], v.stand_xy[1] + away * 1.0
            lo, hi = _ambient(cfg, px, py, P.STORAGE_SENSOR_Z_M), _ambient(cfg, px, py, P.STORAGE_UPPER_SENSOR_Z_M)
            rec.add(v, lo, upper_dose_msvh=hi, sensor_xy=(px, py))
            rec.resolve(cfg, SPECS)
            rec.record_report(v.vid, P.estimate_viewpoint_dose(v, lo, cfg, SPECS, sensor_xy=(px, py), upper_dose_msvh=hi,
                                                              neighbor_doses_msvh=rec.neighbor_doses()))
            for r in rec.revisions(cfg, SPECS, exclude=v.vid):
                front = max(truth[d.serial] for d in r["view"].drums)
                total += 1
                improved += abs(r["revised"]["estimated_surface_dose_msvh"] - front) < abs(r["previous"]["estimated_surface_dose_msvh"] - front)
    assert total >= 10
    assert improved / total >= 0.85


def test_no_revisions_when_everything_is_nominal():
    cfg = _world({})
    for off in (0.0, 1.0, 3.0):
        assert all(not rs for _, _, rs in _reverse_run_with_reports(cfg, off))


def test_revision_report_never_raises_or_clears_alarms_by_itself():
    from nuclear_fleet_nav.inspector_engine import PatrolInspectorEngine
    view = P.build_viewpoints(_world({}))[0]
    ok_dc = {"ok": True, "estimated_surface_dose_msvh": 0.9, "alert_type": "", "ambient_dose_msvh": 0.3, "summary": "정상"}
    bad_dc = {"ok": False, "estimated_surface_dose_msvh": 2.4, "alert_type": "GRADE_MISMATCH", "severity": "HIGH",
              "recommended_action": "RELOCATE_TO_BAY_B", "ambient_dose_msvh": 0.3, "summary": "초과"}
    new_bad = PatrolInspectorEngine._revision_report(
        {"view": view, "previous": {"estimated_surface_dose_msvh": 0.9, "ok": True}, "revised": bad_dc})
    assert new_bad["report_type"] == "DOSE_REVISION" and new_bad["status"] == "OK" and new_bad["severity"] == "INFO"
    assert new_bad["recommended_action"] == "NONE" and "경보는 올리지 않음" in new_bad["summary"]
    cleared = PatrolInspectorEngine._revision_report(
        {"view": view, "previous": {"estimated_surface_dose_msvh": 2.4, "ok": False}, "revised": ok_dc})
    assert cleared["status"] == "OK" and cleared["verdict"] == "DOSE_REVISED" and "경보는 운영자" in cleared["summary"]
