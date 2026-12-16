"""FANUC M-900iB 공식 Isaac Sim 에셋 공통 설정 · 로더 (M-900iB/280, M-900iB/700, M-900iB/700E).

출처: Isaac Sim 6.0 에셋 라이브러리 `Isaac/Robots/Fanuc/<model>` (라이선스 CC BY 4.0, 각 폴더에 LICENSE 동봉).
- 로컬 사본(`isaacsim/fanuc_m900ib700e/usd/<model>/`, 현재 m900ib700e 만 저장소에 있음)이 있으면 그것을,
  없으면 S3 원본 URL 을 바로 참조한다 (m900ib280 · m900ib700 은 원격).
- 세 모델은 링크 · 관절 이름과 평행 링크 구성이 같고, 한계 · 토크 · 속도 · 질량만 다르다.
  700E 에셋은 700 과 한계 · maxForce · 속도 · 관절 위치가 같고 총 질량만 다르다 (2026-12-10 usd-core 로 읽음).
  실기 700E 의 손목 허용 모멘트(J4 · J5 5000 N·m, J6 2800 N·m)는 에셋 maxForce 와 무관하다 - 사양 검사는 따로 한다.
- 에셋 파일은 고치지 않고, 불러온 뒤 덮어쓰는 값도 없다.
  평행 링크: P1(J2_link-P1_link)은 articulation 에서 빠진 루프 닫힘 관절, P2/P2_01 은 수동 관절(드라이브 없음).
  P1/P2 의 physxMimicJoint:rotY:* 속성은 PhysxMimicJointAPI 가 적용되지 않아 PhysX 가 쓰지 않는다.
- 스크립트에서: fa, args = fanuc_asset.select(sys.argv[1:])  (모델 이름 인자 > 환경변수 FANUC_MODEL > DEFAULT)
  SimulationApp 를 만든 뒤에 add_robot() 을 부른다.
"""
import os
from pathlib import Path

ROBOT_DIR = Path(__file__).resolve().parents[1]   # isaacsim/fanuc_m900ib700e
ROOT = ROBOT_DIR
REMOTE_BASE = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.0/Isaac/Robots/Fanuc/"
DEFAULT = "m900ib700e"           # 2026-12-10 결정: 손목 강화형 700E (가반 700 kg, J4 · J5 5000 N·m). 이전 기본 m900ib700 -> m900ib280


class Model:
    ARM = ["J1", "J2", "J3", "J4", "J5", "J6"]
    LINKS = ["robot_base", "J1_link", "J2_link", "J3_link", "J4_link", "J5_link", "J6_link", "P1_link", "P2_link"]
    EE_LINK = "J6_link"
    EE_FRAME = "J6_link/flange/ee_link"
    MIMIC_ATTRS = {"P1": ("J3", 1.0), "P2": ("J3", -1.0)}
    LOOP_JOINT = "P1"
    # 수동 관절 값 = c2*J2 + c3*J3 (probe/play 로 확인: 잔차 < 2e-6 rad). set_joint_positions 로 자세를 바로 놓을 때 사용
    PASSIVE = {"P2": (0.0, 1.0), "P2_01": (0.0, -1.0)}

    def __init__(self, name, title, expect, mass):
        self.NAME, self.TITLE, self.EXPECT, self.MASS = name, title, expect, mass
        self.ROOT = ROOT
        self.ASSET_DIR = ROBOT_DIR / "usd" / name
        self.LOCAL_USD = self.ASSET_DIR / f"{name}.usd"
        self.REMOTE_DIR = REMOTE_BASE + name + "/"
        self.ASSET_FILES = [f"{name}.usd", f"configuration/{name}_base.usd", f"configuration/{name}_physics.usd",
                            f"configuration/{name}_sensor.usd", "LICENSE"]

    def asset_path(self):
        return str(self.LOCAL_USD) if self.LOCAL_USD.exists() else self.REMOTE_DIR + f"{self.NAME}.usd"

    def add_robot(self, prim_path="/World/Robot"):
        """현재 stage 에 로봇을 참조로 넣고 articulation root 경로를 돌려준다."""
        from pxr import UsdPhysics
        from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
        add_reference_to_stage(self.asset_path(), prim_path)
        stage = get_current_stage()
        return [p.GetPath().pathString for p in stage.Traverse()
                if p.HasAPI(UsdPhysics.ArticulationRootAPI) and p.GetPath().pathString.startswith(prim_path)][0]

    def full_positions(self, names, q):
        """q: {관절: rad} (J1~J6) -> articulation 전체 DOF 배열 (수동 관절은 PASSIVE 관계로 채움)"""
        import numpy as np
        full = np.zeros(len(names))
        idx = {n: i for i, n in enumerate(names)}
        for n, v in q.items():
            if n in idx:
                full[idx[n]] = v
        for n, (c2, c3) in self.PASSIVE.items():
            if n in idx:
                full[idx[n]] = c2 * q.get("J2", 0.0) + c3 * q.get("J3", 0.0)
        return full


# 에셋에서 읽은 값 (2026-12-10). 한계 [deg], maxForce [N*m], maxJointVelocity [deg/s]. FANUC 사양서와 대조한 값은 아니다.
MODELS = {
    "m900ib280": Model("m900ib280", "FANUC M-900iB/280", {
        "J1": (-185.0, 185.0, 20000.0, 110.0), "J2": (-75.0, 76.0, 30000.0, 105.0), "J3": (-66.0, 66.0, 30000.0, 100.0),
        "J4": (-360.0, 360.0, 6000.0, 125.0), "J5": (-125.0, 125.0, 6000.0, 125.0), "J6": (-360.0, 360.0, 4000.0, 205.0)},
        mass=1699.1),
    "m900ib700": Model("m900ib700", "FANUC M-900iB/700", {
        "J1": (-180.0, 180.0, 30000.0, 80.0), "J2": (-64.0, 90.0, 40000.0, 80.0), "J3": (-70.0, 70.0, 40000.0, 80.0),
        "J4": (-360.0, 360.0, 20000.0, 100.0), "J5": (-122.0, 122.0, 20000.0, 100.0), "J6": (-360.0, 360.0, 8000.0, 160.0)},
        mass=2800.1),
    "m900ib700e": Model("m900ib700e", "FANUC M-900iB/700E", {
        "J1": (-180.0, 180.0, 30000.0, 80.0), "J2": (-64.0, 90.0, 40000.0, 80.0), "J3": (-70.0, 70.0, 40000.0, 80.0),
        "J4": (-360.0, 360.0, 20000.0, 100.0), "J5": (-122.0, 122.0, 20000.0, 100.0), "J6": (-360.0, 360.0, 8000.0, 160.0)},
        mass=3029.9),
}


def select(args):
    """args 에서 모델 이름(MODELS 키)을 뽑는다 -> (Model, 나머지 인자)"""
    args = list(args)
    names = [a for a in args if a in MODELS]
    name = names[0] if names else os.environ.get("FANUC_MODEL", DEFAULT)
    if name not in MODELS:
        raise SystemExit(f"알 수 없는 모델 {name!r}: {sorted(MODELS)}")
    return MODELS[name], [a for a in args if a not in MODELS]
