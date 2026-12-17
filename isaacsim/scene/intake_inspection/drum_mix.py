"""반입 드럼 구성: 확률과 시드로 드럼 하나하나의 등급 · 파손 · 방사선 계측값을 뽑습니다.

pxr · Isaac Sim 없이 import 할 수 있습니다 (PyYAML 만 사용).

  load_mix()                 config/drum_mix.yaml + 시설의 선량 기준을 읽은 DrumMix
  DrumMix.drum(n)            n 번째(1 부터) 드럼. seed 와 n 만으로 정해지므로 언제 뽑아도 같습니다
  DrumMix.decide(drum)       게이트 판정: (경로 STRAIGHT | BYPASS | DECON, 사유 목록)

판정 규칙은 시설 라우터(facility/conveyor_router.py 의 classify_route)의 첫 분기와 같습니다:
파손이 있거나 계측 선량률이 한도(2.0 mSv/h)를 넘으면 핫셀 우회 터널로 보냅니다.

파손 여부는 아직 카메라 모델이 아니라 드럼에 적힌 값(뽑을 때 정한 값)을 그대로 씁니다. 모델을 연결하면
decide 에 넘기는 damaged 만 모델 결과로 바꾸면 됩니다.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import random
from typing import Dict, List, Optional, Tuple

import yaml

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
CONFIG = FEATURE_DIR / "config" / "drum_mix.yaml"
DRUM_SPECS = SCENE_DIR / "facility" / "config" / "drum_specs.yaml"

GRADE_OF_LABEL = {"low": "A", "intermediate": "B"}      # 라벨 종류 -> 법정 등급 (drum_specs.yaml 의 radiation_grades 키)
# 게이트가 정하는 경로. BYPASS 는 첫 분기(우회 터널), DECON 은 둘째 분기(제염 부스 쪽). 값은 conveyor_diverter 와 같습니다.
STRAIGHT, BYPASS, DECON = "straight", "divert", "decon"
ROUTES = (STRAIGHT, BYPASS, DECON)

DAMAGE_KINDS = ("dents", "dent_side", "crushed_top", "buckled", "squashed")     # drum_damage.KINDS 와 같아야 합니다


@dataclass(frozen=True)
class IntakeDrum:
    """컨베이어에 올리는 드럼 하나."""
    index: int                      # 몇 번째 드럼인지 (1 부터)
    serial: str                     # 10 자리 일련번호
    label: str                      # "intermediate" | "low"
    grade: str                      # "A" | "B"
    mass_kg: float
    damage: Optional[str]           # 파손 종류, 없으면 None
    damage_seed: int
    damage_face_deg: float          # 파손이 향하는 방위 (드럼 좌표)
    dose_msvh: float                # 실제 표면 선량률
    dose_outlier: bool              # 한도를 넘는 이상치로 뽑혔는지
    dose_measured_msvh: float       # 게이트 계측값 (실제 값 x 계측 잡음)
    contaminated: bool = False      # 겉면 오염(얼룩)이 있는지
    contamination_seed: int = 0     # 얼룩 무늬 번호 (contamination.py)

    @property
    def damaged(self) -> bool:
        return self.damage is not None

    def describe(self) -> str:
        level = "중준위" if self.label == "intermediate" else "저준위"
        damage = f"파손 {self.damage}" if self.damage else "정상 외형"
        stain = ", 겉면 오염" if self.contaminated else ""
        return f"#{self.index} {level} {self.mass_kg:.0f} kg, {damage}{stain}, 선량 {self.dose_measured_msvh:.2f} mSv/h"


def _weights(table: Dict[str, float], allowed, what: str) -> Tuple[Tuple[str, ...], Tuple[float, ...]]:
    unknown = set(table) - set(allowed)
    if unknown:
        raise ValueError(f"{what}: 모르는 항목 {sorted(unknown)}; {tuple(allowed)} 중에서 고르세요")
    names = tuple(name for name in allowed if float(table.get(name, 0.0)) > 0.0)
    values = tuple(float(table[name]) for name in names)
    if not names or any(v < 0.0 for v in table.values()):
        raise ValueError(f"{what}: 비율은 0 이상이고 하나는 0 보다 커야 합니다")
    return names, values


def _probability(value, what: str) -> float:
    value = float(value)
    if not 0.0 <= value <= 1.0:
        raise ValueError(f"{what} 는 0 ~ 1 이어야 합니다: {value}")
    return value


@dataclass(frozen=True)
class DrumMix:
    seed: int
    interval_sec: float
    first_delay_sec: float
    count: int                                  # 0 = 계속
    drum_yaw_deg: float
    labels: Tuple[str, ...]
    label_weights: Tuple[float, ...]
    damage_probability: float
    damage_kinds: Tuple[str, ...]
    damage_weights: Tuple[float, ...]
    damage_face_deg: Tuple[float, float]
    outlier_probability: float
    outlier_msvh: Tuple[float, float]
    normal_msvh: Dict[str, Tuple[float, float]]     # 라벨 -> 정상 선량 범위
    dose_limit_msvh: float
    dose_noise_sigma_ratio: float
    mass_kg: Dict[str, Tuple[float, float]]
    serial_base: int
    serial_pool: int
    contamination_probability: float = 0.0
    contamination_pool: int = 24

    def drum(self, index: int) -> IntakeDrum:
        if index < 1:
            raise ValueError("드럼 번호는 1 부터입니다")
        # 드럼마다 따로 만든 난수열: 앞 드럼을 몇 개 뽑았는지와 상관없이 n 번째 드럼은 늘 같습니다.
        rng = random.Random(f"intake-drum:{self.seed}:{index}")
        label = rng.choices(self.labels, self.label_weights)[0]
        mass = round(rng.uniform(*self.mass_kg[label]), 1)
        damaged = rng.random() < self.damage_probability
        kind = rng.choices(self.damage_kinds, self.damage_weights)[0]
        damage_seed = rng.randrange(1, 1_000_000)
        face = round(rng.uniform(*self.damage_face_deg) % 360.0, 1)
        outlier = rng.random() < self.outlier_probability
        normal = rng.uniform(*self.normal_msvh[label])
        high = rng.uniform(*self.outlier_msvh)
        dose = round(high if outlier else normal, 3)
        measured = round(max(0.0, dose * (1.0 + rng.gauss(0.0, self.dose_noise_sigma_ratio))), 3)
        # 오염은 맨 뒤에 뽑습니다: 앞의 값들이 오염 항목이 없던 때와 같게 나옵니다.
        contaminated = rng.random() < self.contamination_probability
        stain = rng.randrange(self.contamination_pool)
        return IntakeDrum(
            index=index,
            serial=f"{self.serial_base + (index - 1) % self.serial_pool + 1:010d}",
            label=label,
            grade=GRADE_OF_LABEL[label],
            mass_kg=mass,
            damage=kind if damaged else None,
            damage_seed=damage_seed,
            damage_face_deg=face,
            dose_msvh=dose,
            dose_outlier=outlier,
            dose_measured_msvh=measured,
            contaminated=contaminated,
            contamination_seed=stain,
        )

    def drums(self, n: int) -> List[IntakeDrum]:
        return [self.drum(i) for i in range(1, n + 1)]

    def decide(self, drum: IntakeDrum, damaged: Optional[bool] = None,
               contaminated: Optional[bool] = None) -> Tuple[str, List[str]]:
        """게이트 판정. damaged · contaminated 를 주면 그 값(카메라 모델 결과)을, 생략하면 드럼에 적힌 값을 씁니다.

        돌려주는 값: (경로, 사유 목록). 경로는 STRAIGHT | BYPASS | DECON 입니다.
          파손                      -> BYPASS (첫 분기, 우회 터널)
          파손은 아니고 겉면 오염     -> DECON  (둘째 분기, 제염)
          둘 다 아니고 선량 한도 초과 -> BYPASS
        사유에는 해당하는 것을 모두 적습니다 (경로는 위 순서로 정함).
        """
        is_damaged = drum.damaged if damaged is None else bool(damaged)
        is_contaminated = drum.contaminated if contaminated is None else bool(contaminated)
        over = drum.dose_measured_msvh > self.dose_limit_msvh
        reasons = []
        if is_damaged:
            reasons.append(f"파손 {drum.damage or '검출'}")
        if is_contaminated:
            reasons.append("겉면 오염")
        if over:
            reasons.append(f"선량 {drum.dose_measured_msvh:.2f} > {self.dose_limit_msvh:g} mSv/h")
        route = BYPASS if is_damaged else DECON if is_contaminated else BYPASS if over else STRAIGHT
        return route, reasons

    def expected_share(self) -> Dict[str, float]:
        """설정대로라면 나올 비율 (파손, 오염, 선량 이상치는 서로 독립으로 뽑습니다)."""
        p_d, p_o, p_c = self.damage_probability, self.outlier_probability, self.contamination_probability
        return dict(damaged=p_d, dose_outlier=p_o, contaminated=p_c,
                    divert=p_d + (1.0 - p_d) * (1.0 - p_c) * p_o, decon=(1.0 - p_d) * p_c,
                    **{label: w / sum(self.label_weights) for label, w in zip(self.labels, self.label_weights)})


def load_mix(config_path: Optional[Path] = None, drum_specs_path: Optional[Path] = None, **overrides) -> DrumMix:
    """설정을 읽습니다. overrides 로 seed, interval_sec, count, damage_probability, outlier_probability, contamination_probability 를 바꿀 수 있습니다."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    specs = yaml.safe_load(Path(drum_specs_path or DRUM_SPECS).read_text(encoding="utf-8"))
    nested = {"damage_probability": ("damage", "probability"), "outlier_probability": ("radiation", "outlier_probability"),
              "contamination_probability": ("contamination", "probability")}
    cfg.setdefault("contamination", {})
    for key, value in overrides.items():
        if key not in ("seed", "interval_sec", "first_delay_sec", "count", "drum_yaw_deg") and key not in nested:
            raise KeyError(f"바꿀 수 없는 값 {key!r}")
        if value is None:
            continue
        if key in nested:
            cfg[nested[key][0]][nested[key][1]] = value
        else:
            cfg[key] = value
    limit = float(specs["radiation_policy"]["korad_surface_dose_limit_msvh"])
    noise = float(specs["virtual_sensors"]["dose_noise_sigma_ratio"])
    radiation, damage = cfg["radiation"], cfg["damage"]
    labels, label_weights = _weights(cfg["grade"], tuple(GRADE_OF_LABEL), "grade")
    kinds, kind_weights = _weights(damage["kinds"], DAMAGE_KINDS, "damage.kinds")
    headroom = float(radiation["normal_headroom"])
    floor = float(radiation.get("normal_floor_msvh", 0.0))
    normal = {}
    for label, grade in GRADE_OF_LABEL.items():
        g = specs["radiation_grades"][grade]
        lo, hi = max(float(g["dose_msvh_min"]), floor), min(float(g["dose_msvh_max"]), limit * headroom)
        if not 0.0 <= lo < hi:
            raise ValueError(f"{label}: 정상 선량 범위가 비었습니다 ({lo}, {hi})")
        normal[label] = (lo, hi)
    outlier = tuple(float(v) for v in radiation["outlier_msvh"])
    if not limit < outlier[0] <= outlier[1]:
        raise ValueError(f"radiation.outlier_msvh 는 한도 {limit:g} mSv/h 보다 커야 합니다: {outlier}")
    if outlier[0] * (1.0 - 4.0 * noise) <= limit:
        raise ValueError("radiation.outlier_msvh 의 아래 끝이 한도에 너무 가까워 계측 잡음으로 한도 아래로 읽힐 수 있습니다")
    interval = float(cfg["interval_sec"])
    if interval <= 0.0:
        raise ValueError("interval_sec 는 0 보다 커야 합니다")
    face = tuple(float(v) for v in damage["face_deg"])
    if face[0] > face[1]:
        raise ValueError("damage.face_deg 는 [작은 값, 큰 값] 입니다")
    mass = {label: tuple(float(v) for v in cfg["mass_kg"][label]) for label in GRADE_OF_LABEL}
    serial = cfg["serial"]
    if int(serial["pool"]) < 1:
        raise ValueError("serial.pool 은 1 이상이어야 합니다")
    return DrumMix(
        seed=int(cfg["seed"]),
        interval_sec=interval,
        first_delay_sec=float(cfg["first_delay_sec"]),
        count=int(cfg["count"]),
        drum_yaw_deg=float(cfg["drum_yaw_deg"]),
        labels=labels,
        label_weights=label_weights,
        damage_probability=_probability(damage["probability"], "damage.probability"),
        damage_kinds=kinds,
        damage_weights=kind_weights,
        damage_face_deg=face,
        outlier_probability=_probability(radiation["outlier_probability"], "radiation.outlier_probability"),
        outlier_msvh=outlier,
        normal_msvh=normal,
        dose_limit_msvh=limit,
        dose_noise_sigma_ratio=noise,
        mass_kg=mass,
        serial_base=int(serial["base"]),
        serial_pool=int(serial["pool"]),
        contamination_probability=_probability(cfg["contamination"].get("probability", 0.0), "contamination.probability"),
        contamination_pool=max(1, int(cfg["contamination"].get("pool", 24))),
    )
