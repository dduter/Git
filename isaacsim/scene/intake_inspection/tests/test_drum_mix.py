"""반입 드럼 구성: 시드 재현, 확률, 선량 이상치, 게이트 판정 (Isaac Sim 없이 실행).

    python3 -m pytest -q isaacsim/scene/intake_inspection/tests
"""
from pathlib import Path
import sys

import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import drum_damage, drum_mix as dm  # noqa: E402

N = 4000


@pytest.fixture(scope="module")
def mix():
    return dm.load_mix()


@pytest.fixture(scope="module")
def drums(mix):
    return mix.drums(N)


def test_module_is_pure_python():
    text = (dm.FEATURE_DIR / "drum_mix.py").read_text(encoding="utf-8")
    assert "pxr" not in text.replace("pxr · Isaac", "") and "import omni" not in text


def test_damage_kinds_match_the_damage_module():
    assert dm.DAMAGE_KINDS == tuple(drum_damage.KINDS)


def test_limits_come_from_the_facility_drum_specs(mix):
    specs = yaml.safe_load(dm.DRUM_SPECS.read_text(encoding="utf-8"))
    assert mix.dose_limit_msvh == specs["radiation_policy"]["korad_surface_dose_limit_msvh"] == 2.0
    assert mix.dose_noise_sigma_ratio == specs["virtual_sensors"]["dose_noise_sigma_ratio"]
    assert mix.normal_msvh["low"] == (0.1, 0.5)
    assert mix.normal_msvh["intermediate"] == (0.5, pytest.approx(1.9))        # 한도 바로 아래에서 자름
    # 시설 라우터의 첫 분기 기준과 같은 한도
    from facility.conveyor_router import KORAD_DOSE_LIMIT_MSVH
    assert mix.dose_limit_msvh == KORAD_DOSE_LIMIT_MSVH


def test_same_seed_gives_the_same_drums_in_any_order(mix):
    again = dm.load_mix()
    assert [again.drum(i) for i in (7, 3, 1, 250)] == [mix.drum(i) for i in (7, 3, 1, 250)]
    assert mix.drum(5) == mix.drums(9)[4]
    other = dm.load_mix(seed=mix.seed + 1)
    assert [other.drum(i) for i in range(1, 30)] != [mix.drum(i) for i in range(1, 30)]
    with pytest.raises(ValueError):
        mix.drum(0)


def test_shares_follow_the_configured_probabilities(mix, drums):
    share = mix.expected_share()
    def near(count, p):
        sigma = (p * (1 - p) / N) ** 0.5
        return abs(count / N - p) < 4 * sigma
    assert near(sum(d.label == "intermediate" for d in drums), share["intermediate"])
    assert near(sum(d.damaged for d in drums), mix.damage_probability)
    assert near(sum(d.dose_outlier for d in drums), mix.outlier_probability)
    damaged = [d for d in drums if d.damaged]
    total = sum(mix.damage_weights)
    for kind, weight in zip(mix.damage_kinds, mix.damage_weights):
        p = weight / total
        assert abs(sum(d.damage == kind for d in damaged) / len(damaged) - p) < 4 * (p * (1 - p) / len(damaged)) ** 0.5
    assert near(sum(d.contaminated for d in drums), mix.contamination_probability)
    assert near(sum(mix.decide(d)[0] == dm.BYPASS for d in drums), share["divert"])
    assert near(sum(mix.decide(d)[0] == dm.DECON for d in drums), share["decon"])
    # 여덟 가지 조합이 모두 나옴: 파손 x 오염 x 선량
    assert len({(d.damaged, d.contaminated, d.dose_outlier) for d in drums}) == 8
    assert len({d.contamination_seed for d in drums}) == mix.contamination_pool    # 얼룩 무늬를 돌려 씀


def test_grade_label_mass_and_serial(mix, drums):
    for d in drums[:400]:
        assert (d.label, d.grade) in (("intermediate", "A"), ("low", "B"))
        lo, hi = mix.mass_kg[d.label]
        assert lo <= d.mass_kg <= hi and 100.0 <= d.mass_kg <= 380.0       # 드럼 에셋의 질량 범위 안
        assert len(d.serial) == 10 and d.serial.isdigit()
        assert 0.0 <= d.damage_face_deg < 360.0
    assert mix.drum(1).serial == f"{mix.serial_base + 1:010d}"
    assert mix.drum(mix.serial_pool + 1).serial == mix.drum(1).serial        # 번호를 돌려 씀
    assert len({d.serial for d in drums}) == mix.serial_pool


def test_dose_is_inside_the_grade_band_unless_it_is_an_outlier(mix, drums):
    for d in drums:
        if d.dose_outlier:
            assert mix.outlier_msvh[0] <= d.dose_msvh <= mix.outlier_msvh[1]
            assert d.dose_measured_msvh > mix.dose_limit_msvh               # 잡음이 있어도 한도 위로 읽힘
        else:
            lo, hi = mix.normal_msvh[d.label]
            assert lo <= d.dose_msvh <= hi
            assert d.dose_measured_msvh <= mix.dose_limit_msvh              # 정상 드럼은 한도를 넘게 읽히지 않음
        assert abs(d.dose_measured_msvh / d.dose_msvh - 1.0) < 6 * mix.dose_noise_sigma_ratio
    assert any(d.dose_measured_msvh != d.dose_msvh for d in drums[:20])


def test_decide_matches_the_facility_router_for_drums_without_contamination(mix, drums):
    from facility.conveyor_router import DrumSpecInput, FacilityConveyorRouter

    for d in [d for d in drums if not d.contaminated][:600]:
        route, reasons = mix.decide(d)
        spec = DrumSpecInput(d.serial, legal_grade=d.grade, dose_msvh=d.dose_measured_msvh, damaged=d.damaged)
        assert (route == dm.BYPASS) == (FacilityConveyorRouter.classify_route(None, spec) == "HIGH_DOSE_BYPASS")
        assert route in (dm.BYPASS, dm.STRAIGHT) and bool(reasons) == (route == dm.BYPASS)
        assert spec.label_variant == d.label
    clean = next(d for d in drums if not d.damaged and not d.dose_outlier and not d.contaminated)
    assert mix.decide(clean) == (dm.STRAIGHT, [])
    assert mix.decide(clean, damaged=True)[0] == dm.BYPASS             # 모델이 파손으로 본 경우
    assert mix.decide(clean, contaminated=True) == (dm.DECON, ["겉면 오염"])
    both = next(d for d in drums if d.damaged and d.dose_outlier and not d.contaminated)
    assert len(mix.decide(both)[1]) == 2
    assert "kg" in clean.describe() and "mSv/h" in clean.describe()


def test_contaminated_drums_go_to_the_second_branch_unless_damaged(mix, drums):
    seen = set()
    for d in drums:
        route, reasons = mix.decide(d)
        over = d.dose_measured_msvh > mix.dose_limit_msvh
        if d.damaged:
            assert route == dm.BYPASS                                  # 파손이면 오염이 있어도 첫 분기
        elif d.contaminated:
            assert route == dm.DECON                                   # 파손이 아닌 오염: 선량과 상관없이 둘째 분기
        else:
            assert route == (dm.BYPASS if over else dm.STRAIGHT)  # 오염은 없고 선량만 이상: 첫 분기
        assert len(reasons) == d.damaged + d.contaminated + over
        assert d.contaminated == ("오염" in d.describe())
        seen.add((d.damaged, d.contaminated, over, route))
    assert len(seen) == 8
    assert dm.ROUTES == ("straight", "divert", "decon")               # conveyor_diverter 의 경로 이름과 같음


def test_contamination_does_not_change_the_other_draws(mix):
    without = dm.load_mix(contamination_probability=0.0)
    keys = ("serial", "label", "mass_kg", "damage", "damage_seed", "damage_face_deg", "dose_msvh", "dose_measured_msvh")
    for a, b in zip(mix.drums(200), without.drums(200)):
        assert all(getattr(a, k) == getattr(b, k) for k in keys) and not b.contaminated
    assert without.expected_share()["decon"] == 0.0


def test_overrides_and_validation(tmp_path):
    mix = dm.load_mix(seed=5, interval_sec=4.0, count=12)
    assert (mix.seed, mix.interval_sec, mix.count) == (5, 4.0, 12)
    with pytest.raises(KeyError):
        dm.load_mix(damage=0.5)
    cfg = yaml.safe_load(dm.CONFIG.read_text(encoding="utf-8"))

    def broken(change):
        bad = yaml.safe_load(yaml.safe_dump(cfg))
        change(bad)
        path = tmp_path / "mix.yaml"
        path.write_text(yaml.safe_dump(bad), encoding="utf-8")
        return path

    with pytest.raises(ValueError):
        dm.load_mix(broken(lambda c: c["damage"].update(probability=1.2)))
    with pytest.raises(ValueError):
        dm.load_mix(broken(lambda c: c["radiation"].update(outlier_msvh=[1.5, 3.0])))      # 한도 아래
    with pytest.raises(ValueError):
        dm.load_mix(broken(lambda c: c["damage"]["kinds"].update(melted=0.1)))
    with pytest.raises(ValueError):
        dm.load_mix(broken(lambda c: c.update(grade={"intermediate": 0.0, "low": 0.0})))
    only_low = dm.load_mix(broken(lambda c: c.update(grade={"low": 1.0})))
    assert {d.label for d in only_low.drums(50)} == {"low"}
    none_damaged = dm.load_mix(broken(lambda c: c["damage"].update(probability=0.0)))
    assert not any(d.damaged for d in none_damaged.drums(200))
