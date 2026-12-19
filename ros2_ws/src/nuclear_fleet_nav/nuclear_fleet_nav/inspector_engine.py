"""순찰 점검 판정 엔진 (`inspector_engine.py` — `/patrol/inspector` 노드의 순수 파이썬 코어).

역할:
- 마스트 2축 Pan-Tilt 촬영 각도(`camera_pan_deg`, `tier`) 결정
- 촬영 이미지 OpenCV/ZXing 바코드·숫자 판독 + 감마(0.6, 1.8, 2.2) 조명 보정
- 하단(0.55 m)·상단(1.58 m) 2채널 선량 연립 역산(`estimate_viewpoint_dose`) 및
  단일 이상 드럼 NNLS 특정(`localize_hot_drum`)
- 팔레트 면·격리 구역 정형 판정(`verdict`, `recommended_action`, `inspections.jsonl` 기록)
"""

from __future__ import annotations

import base64
import importlib.util
import json
import math
from pathlib import Path
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from nuclear_fleet_nav.pallet_inspection import (
    DoseReconciler,
    ManagerSlotManifestProvider,
    Viewpoint,
    YamlSlotManifestProvider,
    apply_dose_check,
    build_viewpoints,
    database,
    estimate_quarantine_zone_dose,
    estimate_viewpoint_dose,
    evaluate,
    localize_hot_drum,
)

DOSE_LOCALIZE_OFFSETS_M: Tuple[float, float] = (-0.34, 0.34)


def _boxes_same_label(a: Sequence[int], b: Sequence[int]) -> bool:
    if len(a) < 4 or len(b) < 4:
        return False
    ax, ay, aw, ah = float(a[0]), float(a[1]), float(a[2]), float(a[3])
    bx, by, bw, bh = float(b[0]), float(b[1]), float(b[2]), float(b[3])
    ix = max(0.0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0.0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    iou = inter / (aw * ah + bw * bh - inter + 1e-6)
    if iou >= 0.35:
        return True
    acx, acy = ax + aw * 0.5, ay + ah * 0.5
    bcx, bcy = bx + bw * 0.5, by + bh * 0.5
    return (bx <= acx <= bx + bw and by <= acy <= by + bh) or (ax <= bcx <= ax + aw and ay <= bcy <= ay + ah)


def merge_single_photo_reads(raw_reads: Sequence[Dict[str, Any]], expected_serials: Sequence[str]) -> List[Dict[str, Any]]:
    """단일 촬영 이미지의 원본·감마 보정 판독에서 물리적으로 같은 라벨 박스(`box`)는 가장 신뢰도 높은 판독 하나만 남깁니다."""
    exp = {str(s) for s in expected_serials}

    def _rank(r: Dict[str, Any]) -> Tuple[int, float]:
        st = str(r.get("status") or "")
        ser = str(r.get("serial") or "")
        if st == "PASS" and ser in exp:
            pri = 0
        elif st == "PASS":
            pri = 1
        elif st == "MISMATCH":
            pri = 2
        elif st in ("CODE_CONFLICT", "UNREGISTERED"):
            pri = 3
        else:
            pri = 4
        return (pri, -float(r.get("kind_score") or 0.0))

    clusters: List[Dict[str, Any]] = []
    for r in raw_reads:
        box = r.get("box")
        if not isinstance(box, (list, tuple)) or len(box) < 4:
            clusters.append(r)
            continue
        matched_idx = None
        for idx, cur in enumerate(clusters):
            cbox = cur.get("box")
            if isinstance(cbox, (list, tuple)) and _boxes_same_label(box, cbox):
                matched_idx = idx
                break
        if matched_idx is None:
            clusters.append(r)
        elif _rank(r) < _rank(clusters[matched_idx]):
            clusters[matched_idx] = r
    return clusters


def compute_pan_deg_for_view(view: Viewpoint, robot_pose_map: Optional[Sequence[float]]) -> float:
    """차체 현재 자세(`(x, y, yaw)`)에서 팔레트 중심(`view.look_at`)을 바라보는 마스트 Pan 각도(deg)."""
    if robot_pose_map is not None and len(robot_pose_map) >= 3:
        rx, ry, ryaw = float(robot_pose_map[0]), float(robot_pose_map[1]), float(robot_pose_map[2])
        target_yaw = math.atan2(view.look_at[1] - ry, view.look_at[0] - rx)
        return round(math.degrees(math.atan2(math.sin(target_yaw - ryaw), math.cos(target_yaw - ryaw))), 2)
    return -90.0 if view.look_at[1] < view.stand_xy[1] else 90.0



PNG_MAGIC = b"\x89PNG\r\n\x1a\n"
CAPTURE_MAX_BYTES = 8 * 1024 * 1024


def localize_capture(data: Dict[str, Any], out_dir: Path) -> Dict[str, Any]:
    """Isaac Sim 촬영 응답 (`/patrol/sim/cam/captures`) 의 사진을 이 PC 에서 열 수 있는 파일로 바꿉니다.

    Isaac Sim 은 사진을 자기 PC 에 저장하고 그 경로 (`path`) 와 함께 PNG 자체 (`png_base64`) 를 실어 보냅니다.
    ROS 2 노드가 다른 PC 에서 돌면 그 경로가 없으므로, `path` 가 이 PC 에 없고 `png_base64` 가 있으면 `out_dir` 에
    같은 이름으로 저장하고 `path` 를 그 파일로 바꿉니다 (원래 경로는 `sim_path`). 같은 PC 면 그대로 둡니다.
    돌려주는 dict 에는 `png_base64` 를 남기지 않습니다 (점검 기록이 커지지 않게)."""
    out = {k: v for k, v in data.items() if k != "png_base64"}
    encoded = data.get("png_base64")
    path = str(data.get("path") or "")
    if not path or Path(path).is_file() or not isinstance(encoded, str):
        return out
    try:
        image = base64.b64decode(encoded, validate=True)
    except (ValueError, TypeError):
        out["image_error"] = "png_base64 를 풀 수 없음"
        return out
    if not image.startswith(PNG_MAGIC) or len(image) > CAPTURE_MAX_BYTES:
        out["image_error"] = "PNG 가 아니거나 너무 큼"
        return out
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    local = out_dir / Path(path).name
    local.write_bytes(image)
    out["sim_path"] = path
    out["path"] = str(local)
    return out


class PatrolInspectorEngine:
    """`rclpy` 없이 단위 테스트 가능한 점검 세션·판독·2채널 선량 판정기."""

    def __init__(
        self,
        facility_zones: Dict[str, Any],
        drum_specs: Optional[Dict[str, Any]],
        out_dir: Path,
        *,
        reader_dir: Optional[Path] = None,
        capture_fn: Optional[Callable[[Dict[str, Any]], Optional[Dict[str, Any]]]] = None,
        live_dose_fn: Optional[Callable[[], Tuple[float, Optional[float], Optional[Tuple[float, float]]]]] = None,
        read_fn: Optional[Callable[[str, Viewpoint], Tuple[List[Dict[str, Any]], Dict[str, Dict[str, Any]]]]] = None,
        reconcile_neighbor_dose: bool = True,
    ) -> None:
        self.facility_zones = facility_zones
        self.drum_specs = drum_specs or {}
        self.out_dir = Path(out_dir)
        self._capture_fn = capture_fn
        self._live_dose_fn = live_dose_fn
        self._custom_read_fn = read_fn
        # 정차 위치마다 이웃 드럼을 '정상 공칭'으로 가정하면 이웃에 이상 드럼이 있을 때 먼 곳일수록 오차가 큽니다.
        # 다른 정차 위치의 추정값을 이웃 값으로 쓰도록 측정을 모아 함께 풉니다 (False 면 이전 동작).
        self.dose_reconciler: Optional[DoseReconciler] = DoseReconciler() if reconcile_neighbor_dose else None

        self.manifest: Any = YamlSlotManifestProvider(facility_zones)
        self.manifest_source: str = "yaml"
        self._manager_manifest = ManagerSlotManifestProvider(facility_zones)
        self.viewpoints: Dict[str, Viewpoint] = {}
        self.db: Dict[str, str] = {}
        self.refresh_manifest()

        self.reader = None
        self.templates = None
        self.reader_error: str = ""
        if reader_dir is not None and self._custom_read_fn is None:
            self._load_reader(Path(reader_dir))

        self.sessions: Dict[str, Dict[str, Any]] = {}
        self.inspected_count: int = 0

    def _load_reader(self, reader_dir: Path) -> None:
        textures_dir = reader_dir / "textures"
        script_path = reader_dir / "label_reader.py"
        try:
            mod = None
            try:
                mod = importlib.import_module("drum_vision.label_reader")
            except ImportError:
                if script_path.is_file():
                    spec = importlib.util.spec_from_file_location("opencv_label_reader", str(script_path))
                    mod = importlib.util.module_from_spec(spec)
                    spec.loader.exec_module(mod)
            if mod is None:
                self.reader_error = f"READER_NOT_FOUND:{script_path}"
                return
            self._install_angled_barcode_fallback(mod)
            self.reader = mod
            self.templates = mod.Templates(str(textures_dir))
        except Exception as exc:
            self.reader_error = f"READER_LOAD_ERROR:{exc}"

    @staticmethod
    def _install_angled_barcode_fallback(mod: Any) -> None:
        """`drum_vision.label_reader` 를 직접 수정하지 않고도 비스듬한 Pan-Tilt 라벨 바코드 샤프닝 폴백을 보강합니다."""
        orig_fn = getattr(mod, "read_barcode", None)
        if orig_fn is None or getattr(orig_fn, "_patrol_angled_wrapped", False):
            return
        serial_digits = int(getattr(mod, "SERIAL_DIGITS", 10))

        def _wrapped_read_barcode(gray: Any, quad: Any, label_img: Any, flat: Any = None) -> Optional[str]:
            res = orig_fn(gray, quad, label_img, flat)
            if res is not None or label_img is None or getattr(label_img, "size", 0) == 0:
                return res
            try:
                import cv2
                import zxingcpp

                height = label_img.shape[0]
                band = label_img[int(0.53 * height) : int(0.83 * height)]
                band = cv2.resize(band, None, fx=0.5, fy=1.0, interpolation=cv2.INTER_CUBIC)
                blur = cv2.GaussianBlur(band, (0, 0), 1.5)
                band = cv2.addWeighted(band, 2.0, blur, -1.0, 0)
                band = cv2.copyMakeBorder(band, 10, 10, 25, 25, cv2.BORDER_CONSTANT, value=255)
                for r in zxingcpp.read_barcodes(band, formats=zxingcpp.BarcodeFormat.Code128):
                    t = r.text.strip()
                    if t.isdigit() and len(t) == serial_digits:
                        return t
            except Exception:
                return None
            return None

        _wrapped_read_barcode._patrol_angled_wrapped = True  # type: ignore[attr-defined]
        mod.read_barcode = _wrapped_read_barcode

    def refresh_manifest(self) -> None:
        views = build_viewpoints(self.facility_zones, manifest=self.manifest)
        self.viewpoints = {v.vid: v for v in views}
        self.db = database(views)
        if getattr(self, "dose_reconciler", None) is not None:
            self.dose_reconciler.reset()  # 적재 목록이 바뀌면 드럼 위치가 달라졌을 수 있어 이전 추정값을 버립니다

    def apply_manifest_update(self, payload: Dict[str, Any]) -> bool:
        if "slots" in payload or ("zones" in payload and not isinstance(next(iter(payload["zones"].values()), None), dict)):
            changed = self._manager_manifest.update_from_manifest_json(payload)
        elif "zones" in payload:
            changed = self._manager_manifest.update_from_manager_status_json(payload)
        else:
            changed = self._manager_manifest.update_from_manifest_json(payload)
        self.manifest = self._manager_manifest
        self.manifest_source = "manager"
        self.refresh_manifest()
        return changed

    def _get_or_create_session(self, session_id: str, vid: str) -> Optional[Dict[str, Any]]:
        view = self.viewpoints.get(vid)
        if view is None:
            return None
        sess = self.sessions.get(session_id)
        if sess is None:
            sess = {
                "session_id": session_id,
                "view": view,
                "results": [],
                "photos": [],
                "offsets": [],
                "digits": {},
                "dose": None,
                "dose_samples": [],
                "docking": {},
                "fail": "",
                "revisited": False,
            }
            self.sessions[session_id] = sess
        return sess

    @staticmethod
    def unread_tiers(sess: Dict[str, Any]) -> List[int]:
        view: Viewpoint = sess["view"]
        if not sess["photos"]:
            return list(view.tiers)
        report = evaluate(view, sess["results"])
        missing = set(report["missing"])
        return [t for t in view.tiers if any(d.tier == t and d.serial in missing for d in view.drums)]

    @classmethod
    def is_unread(cls, sess: Dict[str, Any]) -> bool:
        return (not sess["photos"]) or bool(evaluate(sess["view"], sess["results"])["missing"])

    def read_image(
        self,
        path: str,
        view: Viewpoint,
        *,
        tier: Optional[int] = None,
    ) -> Tuple[List[Dict[str, Any]], Dict[str, Dict[str, Any]]]:
        if self._custom_read_fn is not None:
            return self._custom_read_fn(path, view)
        if self.reader is None or self.templates is None:
            return [], {}
        import cv2

        bgr = cv2.imread(path)
        if bgr is None:
            return [], {}
        keys = ("status", "serial", "kind", "label_px", "reason")
        all_expected = {d.serial for d in view.drums}
        tier_expected = {d.serial for d in view.drums if tier is None or d.tier == int(tier)} or all_expected

        def _tier_done(items: Sequence[Dict[str, Any]]) -> bool:
            passed = {str(r.get("serial")) for r in items if r.get("status") == "PASS" and r.get("serial") in all_expected}
            return bool(tier_expected) and tier_expected <= passed

        raw_list = list(self.reader.read_labels(bgr, self.templates, self.db))
        results = merge_single_photo_reads(raw_list, all_expected)
        serial_reads: Dict[str, Dict[str, Any]] = {}
        if not _tier_done(results):
            for result in raw_list:
                if result["status"] != "RETAKE" or result["serial"] is not None:
                    continue
                serial, confidence = self.reader.read_digits(result["_img"], self.templates)
                if serial is None or confidence < self.reader.DIGIT_MIN_MARGIN:
                    continue
                status, serial, reason = self.reader.decide(
                    result["kind"], None, serial, self.db, result["label_px"]
                )
                serial_reads[serial] = {
                    **{k: result[k] for k in keys},
                    "status": status,
                    "serial": serial,
                    "reason": f"{reason} (두 촬영의 숫자 판독 일치)",
                }
            for gamma in (0.6, 1.8, 2.2):
                curve = np.rint(255.0 * (np.arange(256) / 255.0) ** gamma).astype(np.uint8)
                raw_list += list(self.reader.read_labels(cv2.LUT(bgr, curve), self.templates, self.db))
                results = merge_single_photo_reads(raw_list, all_expected)
                if _tier_done(results):
                    break

        cleaned: List[Dict[str, Any]] = []
        for r in results:
            entry = {k: r[k] for k in keys}
            if r.get("digits"):
                entry["digits"] = r["digits"]
            cleaned.append(entry)
        return cleaned, serial_reads

    def step_viewpoint(
        self,
        *,
        session_id: str,
        viewpoint_id: str,
        offset_m: float,
        max_shots_per_tier: int,
        robot_pose_map: Optional[Sequence[float]],
        docking: Dict[str, Any],
    ) -> Dict[str, Any]:
        sess = self._get_or_create_session(session_id, viewpoint_id)
        if sess is None:
            return {"ok": False, "error": f"UNKNOWN_VIEWPOINT:{viewpoint_id}", "complete": True}
        view: Viewpoint = sess["view"]
        sess["docking"] = dict(docking or {})
        pan_deg = compute_pan_deg_for_view(view, robot_pose_map)

        for tier in list(self.unread_tiers(sess)):
            for _ in range(max(1, int(max_shots_per_tier))):
                req_id = f"{view.vid}-t{tier}-{time.monotonic_ns()}-{len(sess['photos'])}"
                cap = (
                    self._capture_fn(
                        {
                            "request_id": req_id,
                            "reason": "PALLET_INSPECTION",
                            "zone_id": view.zone,
                            "viewpoint": view.vid,
                            "tier": int(tier),
                            "camera_pan_deg": pan_deg,
                        }
                    )
                    if self._capture_fn is not None
                    else None
                )
                path = str((cap or {}).get("path") or "")
                if not path or path in sess["photos"]:
                    break
                sess["photos"].append(path)
                sess["offsets"].append(float(offset_m))

                amb_d = (cap or {}).get("ambient_dose_msvh")
                up_d = (cap or {}).get("upper_dose_msvh")
                raw_xy = (cap or {}).get("xy")
                xy = (
                    (float(raw_xy[0]), float(raw_xy[1]))
                    if isinstance(raw_xy, (list, tuple)) and len(raw_xy) >= 2
                    else (
                        (float(robot_pose_map[0]), float(robot_pose_map[1]))
                        if robot_pose_map is not None and len(robot_pose_map) >= 2
                        else None
                    )
                )
                if amb_d is None and self._live_dose_fn is not None:
                    live_lo, live_hi, live_xy = self._live_dose_fn()
                    amb_d = live_lo
                    if up_d is None:
                        up_d = live_hi
                    if xy is None:
                        xy = live_xy

                if sess["dose"] is None and amb_d is not None:
                    sess["dose"] = (
                        float(amb_d),
                        float(up_d) if up_d is not None else None,
                        xy,
                        sess["docking"].get("mid_dist_m"),
                    )
                if amb_d is not None and xy is not None:
                    samples = sess["dose_samples"]
                    if not samples or math.dist(samples[-1][0], xy) > 0.08:
                        samples.append((xy, float(amb_d), float(up_d) if up_d is not None else None))

                photo_idx = len(sess["photos"]) - 1
                reads, serial_reads = self.read_image(path, view, tier=int(tier))
                sess["results"] += [{**r, "photo": photo_idx} for r in reads]
                for serial, read in serial_reads.items():
                    previous = sess["digits"].get(serial)
                    if previous is not None and previous["kind"] == read["kind"]:
                        sess["results"].append({**read, "photo": photo_idx})
                sess["digits"].update(serial_reads)
                if not self.is_unread(sess):
                    return {"ok": True, "complete": True, "unread_tiers": [], "photos": len(sess["photos"])}
                if tier not in self.unread_tiers(sess):
                    break

        unread = self.unread_tiers(sess)
        return {
            "ok": True,
            "complete": not self.is_unread(sess),
            "unread_tiers": unread,
            "photos": len(sess["photos"]),
        }

    def record_dose_sample(
        self,
        *,
        session_id: str,
        viewpoint_id: str,
        offset_m: float,
        robot_pose_map: Optional[Sequence[float]] = None,
        lower_dose_msvh: Optional[float] = None,
        upper_dose_msvh: Optional[float] = None,
        xy: Optional[Sequence[float]] = None,
    ) -> Dict[str, Any]:
        sess = self._get_or_create_session(session_id, viewpoint_id)
        if sess is None:
            return {"ok": False, "error": f"UNKNOWN_VIEWPOINT:{viewpoint_id}"}
        view: Viewpoint = sess["view"]
        lo, hi, live_xy = (0.02, None, None) if self._live_dose_fn is None else self._live_dose_fn()
        use_lo = float(lower_dose_msvh) if lower_dose_msvh is not None else float(lo)
        use_hi = float(upper_dose_msvh) if upper_dose_msvh is not None else (float(hi) if hi is not None else None)
        if xy is not None and len(xy) >= 2:
            use_xy = (float(xy[0]), float(xy[1]))
        elif live_xy is not None:
            use_xy = (float(live_xy[0]), float(live_xy[1]))
        elif robot_pose_map is not None and len(robot_pose_map) >= 2:
            use_xy = (float(robot_pose_map[0]), float(robot_pose_map[1]))
        else:
            sign = -1.0 if view.stand_xy[1] < view.look_at[1] else 1.0
            use_xy = (view.stand_xy[0] + (-sign) * float(offset_m), view.stand_xy[1])
        sess["dose_samples"].append((use_xy, use_lo, use_hi))
        return {"ok": True, "sample_count": len(sess["dose_samples"])}

    def finalize_viewpoint(
        self,
        *,
        session_id: str,
        viewpoint_id: str,
        revisited: bool = False,
        fail: str = "",
        docking: Optional[Dict[str, Any]] = None,
        allow_dose_localize_request: bool = True,
    ) -> Dict[str, Any]:
        sess = self._get_or_create_session(session_id, viewpoint_id)
        if sess is None:
            return {"ok": False, "error": f"UNKNOWN_VIEWPOINT:{viewpoint_id}", "alarm": 1}
        view: Viewpoint = sess["view"]
        zone = view.zone
        sess["revisited"] = bool(revisited)
        if fail:
            sess["fail"] = str(fail)
        if docking:
            sess["docking"] = dict(docking)

        report = evaluate(view, sess["results"])
        neighbor_doses: Optional[Dict[str, float]] = None
        if not sess["photos"]:
            report["status"] = "ALARM"
            report["problems"].append(sess["fail"] or "NO_PHOTO")
            dose_info = None
        else:
            if report["status"] == "RECHECK_NEEDED":
                report["status"] = "ALARM"
            if sess["dose"] is not None:
                dose, upper_dose, xy, mid_dist = sess["dose"]
            elif self._live_dose_fn is not None:
                lo, hi, live_xy = self._live_dose_fn()
                dose, upper_dose, xy, mid_dist = lo, hi, live_xy, sess["docking"].get("mid_dist_m")
            else:
                dose, upper_dose, xy, mid_dist = 0.02, None, None, sess["docking"].get("mid_dist_m")

            if self.dose_reconciler is not None and (sess["dose"] is not None or self._live_dose_fn is not None):
                # 실측이 있을 때만 모읍니다 (측정기가 없을 때의 기본값 0.02 는 실측이 아님)
                self.dose_reconciler.add(view, dose, upper_dose_msvh=upper_dose, sensor_xy=xy, mid_dist_m=mid_dist)
                self.dose_reconciler.resolve(self.facility_zones, self.drum_specs)
                neighbor_doses = self.dose_reconciler.neighbor_doses()
            dose_check = estimate_viewpoint_dose(
                view,
                dose,
                self.facility_zones,
                self.drum_specs,
                sensor_xy=xy,
                mid_dist_m=mid_dist,
                upper_dose_msvh=upper_dose,
                baseline_dose_msvh=getattr(view, "baseline_dose_msvh", None),
                neighbor_doses_msvh=neighbor_doses,
            )
            if neighbor_doses is not None:
                self.dose_reconciler.record_report(view.vid, dose_check)
            if not dose_check["ok"]:
                samples = list(sess["dose_samples"])
                xs = [float(s[0][0]) for s in samples]
                ys = [float(s[0][1]) for s in samples]
                has_wide_span = len(samples) >= 2 and math.hypot(max(xs) - min(xs), max(ys) - min(ys)) >= 0.45
                if allow_dose_localize_request and not has_wide_span:
                    return {
                        "ok": True,
                        "need_dose_localize": True,
                        "offsets_m": list(DOSE_LOCALIZE_OFFSETS_M),
                    }
                loc = localize_hot_drum(view, samples, self.facility_zones, self.drum_specs, neighbor_doses_msvh=neighbor_doses)
                if loc is not None:
                    dose_check["localized_drum"] = loc
                    dose_check["summary"] = (
                        f"{dose_check['summary']} | 특정 드럼: {loc['serial']} "
                        f"({loc['tier']}단, 추정 표면 {loc['estimated_surface_dose_msvh']:.2f} mSv/h, "
                        f"신뢰도 {loc['confidence']:.2f})"
                    )
            apply_dose_check(report, dose_check)
            dose_info = report.get("dose")

        report.update(
            docking=sess["docking"],
            photos=list(sess["photos"]),
            offsets_m=list(sess["offsets"]),
            revisited=bool(sess["revisited"]),
        )
        self.out_dir.mkdir(parents=True, exist_ok=True)
        with (self.out_dir / "inspections.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps({**report, "results": sess["results"]}, ensure_ascii=False) + "\n")

        mark = "정상" if report["status"] == "OK" else "경보"
        tier_doses = (dose_info or {}).get("tier_surface_doses_msvh")
        tier_str = (
            f" tiers={{{','.join(f'T{t}:{v:.2f}' for t, v in sorted(tier_doses.items()))}}}"
            if tier_doses
            else ""
        )
        loc_info = (dose_info or {}).get("localized_drum")
        loc_str = (
            f" hot={loc_info['serial']}(T{loc_info['tier']},{loc_info['estimated_surface_dose_msvh']:.2f}mSv/h)"
            if loc_info
            else ""
        )
        dose_str = (
            f" surf_dose={dose_info['estimated_surface_dose_msvh']:.2f}/{dose_info['zone_limit_msvh']:.2f}mSv/h"
            f"(ambient={dose_info['ambient_dose_msvh']:.3f}){tier_str}{loc_str}"
            if dose_info is not None
            else ""
        )
        summary = (
            f"[INSPECT] {view.vid}: {mark} {report['confirmed']}/{report['expected']}{dose_str} "
            f"photos={len(sess['photos'])} revisit={sess['revisited']} problems={report['problems']}"
        )

        label_problems = [
            p for p in report["problems"]
            if not (dose_info and dose_info["alert_type"] and p.startswith(dose_info["alert_type"]))
        ]
        if report["status"] == "OK":
            verdict = "OK"
            rec_action = "NONE"
            severity = "INFO"
        elif dose_info is not None and not dose_info["ok"]:
            verdict = str(dose_info["alert_type"])
            rec_action = str(dose_info.get("recommended_action") or "INSPECT_DOSE_ANOMALY")
            severity = str(dose_info.get("severity") or "HIGH")
        elif sess.get("fail") == "MISSING_PALLET":
            verdict = "MISSING_PALLET"
            rec_action = "VERIFY_SLOT_INVENTORY"
            severity = "HIGH"
        elif not sess["photos"]:
            verdict = str(sess.get("fail") or "NO_PHOTO")
            rec_action = "RECHECK_VIEWPOINT"
            severity = "MEDIUM"
        elif any(p.startswith(("WRONG_PLACE", "MISMATCH", "UNREGISTERED", "CODE_CONFLICT")) for p in label_problems):
            verdict = "LABEL_MISMATCH"
            rec_action = "VERIFY_DRUM_LABEL"
            severity = "HIGH"
        else:
            verdict = "LABEL_CHECK"
            rec_action = "RECHECK_VIEWPOINT"
            severity = "MEDIUM"

        expected_set = {d.serial for d in view.drums}
        missing_list = list(report["missing"])
        structured = {
            "report_type": "PALLET_VIEWPOINT",
            "zone_id": zone,
            "slot_index": int(getattr(view, "slot_index", 0)),
            "viewpoint": view.vid,
            "side": view.side,
            "status": report["status"],
            "verdict": verdict,
            "severity": severity,
            "recommended_action": rec_action,
            "expected": int(report["expected"]),
            "confirmed": int(report["confirmed"]),
            "confirmed_serials": sorted(expected_set - set(missing_list)),
            "missing_serials": missing_list,
            "problems": list(report["problems"]),
            "ambient_dose_msvh": dose_info.get("ambient_dose_msvh") if dose_info else None,
            "upper_dose_msvh": dose_info.get("upper_dose_msvh") if dose_info else None,
            "estimated_surface_dose_msvh": dose_info.get("estimated_surface_dose_msvh") if dose_info else None,
            "tier_surface_doses_msvh": tier_doses,
            "localized_drum": loc_info,
            "docking": dict(sess["docking"] or {}),
            "snapshot_paths": list(sess["photos"]),
            "offsets_m": list(sess["offsets"]),
            "revisited": bool(sess["revisited"]),
            "manifest_source": self.manifest_source,
            "summary": summary,
        }

        self.sessions.pop(session_id, None)
        self.inspected_count += 1
        revisions: List[Dict[str, Any]] = []
        if neighbor_doses is not None:
            try:
                revisions = [
                    self._revision_report(r)
                    for r in self.dose_reconciler.revisions(self.facility_zones, self.drum_specs, exclude=view.vid)
                ]
            except Exception:  # 수정 보고 실패가 정상 판정을 막으면 안 됩니다
                revisions = []
        return {
            "ok": True,
            "need_dose_localize": False,
            "alarm": 0 if report["status"] == "OK" else 1,
            "verdict": verdict,
            "report": structured,
            "revisions": revisions,
        }

    @staticmethod
    def _revision_report(rev: Dict[str, Any]) -> Dict[str, Any]:
        """이미 보고한 정차 위치를 이후 측정으로 다시 계산한 결과를 '수정 보고'로 만듭니다 (항상 정보 등급 INFO).

        모의 시험(이상 드럼 1~2개를 무작위로 두고 정차 위치 순서도 무작위)에서 판정이 뒤집힌 수정 중
        '경보 해제'는 실제 정상이 거의 전부 맞았지만 '새 경보'는 대부분 틀렸습니다 (정차 위치 +0.5 m 에서 4건 모두 오경보).
        그래서 수정 보고는 경보를 새로 올리지 않고, 기존 경보를 자동으로 해제하지도 않습니다. 운영자가 보고 판단합니다.
        """
        view, prev, dc = rev["view"], rev["previous"], rev["revised"]
        old_est, new_est = float(prev["estimated_surface_dose_msvh"]), float(dc["estimated_surface_dose_msvh"])
        head = f"[수정 보고] {view.vid}: 추정 표면 선량 {old_est:.2f} → {new_est:.2f} mSv/h (이후 측정으로 이웃 드럼 영향을 다시 계산)"
        if not dc["ok"] and prev["ok"]:
            tail = " | 다시 계산하니 기준 초과로 나옵니다 (경보는 올리지 않음, 재점검 권고)"
        elif not dc["ok"]:
            tail = " | 선량 이상 판정은 그대로"
        elif not prev["ok"]:
            tail = " | 다시 계산하니 기준 이내입니다 (기존 경보는 운영자가 확인할 때까지 유지)"
        else:
            tail = ""
        return {
            "report_type": "DOSE_REVISION",
            "zone_id": view.zone,
            "slot_index": int(getattr(view, "slot_index", 0)),
            "viewpoint": view.vid,
            "side": view.side,
            "status": "OK",
            "verdict": "DOSE_REVISED",
            "severity": "INFO",
            "recommended_action": "NONE",
            "ambient_dose_msvh": dc.get("ambient_dose_msvh"),
            "estimated_surface_dose_msvh": new_est,
            "previous_estimated_surface_dose_msvh": old_est,
            "previous_ok": bool(prev["ok"]),
            "revised_ok": bool(dc["ok"]),
            "tier_surface_doses_msvh": dc.get("tier_surface_doses_msvh"),
            "snapshot_paths": [],
            "summary": head + tail,
        }

    def check_quarantine_zone(
        self,
        *,
        zone_id: str,
        sensor_xy: Optional[Sequence[float]] = None,
        ambient_dose_msvh: Optional[float] = None,
    ) -> Dict[str, Any]:
        lo, _, live_xy = (0.02, None, None) if self._live_dose_fn is None else self._live_dose_fn()
        use_dose = float(ambient_dose_msvh) if ambient_dose_msvh is not None else float(lo)
        use_xy = (
            (float(sensor_xy[0]), float(sensor_xy[1]))
            if sensor_xy is not None and len(sensor_xy) >= 2
            else live_xy
        )
        q_dose = estimate_quarantine_zone_dose(
            zone_id,
            use_dose,
            self.facility_zones,
            self.drum_specs,
            sensor_xy=use_xy,
        )
        verdict = "OK" if q_dose["ok"] else str(q_dose["alert_type"])
        structured = {
            "report_type": "QUARANTINE_ZONE",
            "zone_id": str(zone_id).upper(),
            "status": "OK" if q_dose["ok"] else "ALARM",
            "verdict": verdict,
            "severity": "INFO" if q_dose["ok"] else str(q_dose.get("severity") or "HIGH"),
            "recommended_action": "NONE" if q_dose["ok"] else str(q_dose.get("recommended_action") or "CHECK_OVERPACK_SHIELDING"),
            "ambient_dose_msvh": q_dose.get("ambient_dose_msvh"),
            "estimated_surface_dose_msvh": q_dose.get("estimated_surface_dose_msvh"),
            "sensor_xy": q_dose.get("sensor_xy"),
            "manifest_source": self.manifest_source,
            "summary": q_dose["summary"],
        }
        self.inspected_count += 1
        return {
            "ok": True,
            "alarm": 0 if q_dose["ok"] else 1,
            "verdict": verdict,
            "report": structured,
        }
