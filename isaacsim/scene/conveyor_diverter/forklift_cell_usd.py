"""팔레트 교체 셀의 USD (build_intake_line.py --forklift): Forklift C, 적재 자리 · 보충 스택의 4 방향 팔레트.

  Forklift C   NVIDIA 공식 ForkliftC (forklift_c.usd, 조향 뒷바퀴 · 리프트 관절)를 대기 자리 (forklift_cell.home_pose:
               기준점 P 와 포크 방향) 에 참조합니다. 원본의 크기 op (0.01, cm 메시) 는 그대로 두고 위치 · 방향 값만 적습니다.
               forklift_c/goal_nav/isaac_plant.prepare_usd 로 바퀴 구동을 force 형으로, 몸체 · 리프트 질량을 덮어씁니다.
               청정 자동문은 지게차가 지나가므로 문짝 충돌체를 끕니다 (문은 forklift_cell.py 가 열고 닫는 그림).
  팔레트       steel_pallet_v2 로 만든 진입구가 있는 강철 팔레트. 대기 중에는 키네마틱 강체이고 윗면만
               충돌합니다 (포크가 블록에 걸리지 않게, 드럼은 윗면에 섬). 재생 중에는 forklift_cell.py 가 자세를 옮깁니다.
                 Load A / Load B   적재 자리 (ARM #1 이 드럼을 놓는 팔레트)
                 Stack_00 ..       ARM #1 빈 팔레트 보충 스택 (아래부터)
  시설 USD 의 모형 지게차 · 모형 팔레트와 palletizer_usd 의 팔레트 윗면 충돌체(Deck_A/B)는 이 USD 에서 끕니다.
참조 · 텍스처 경로는 만드는 USD 기준 상대 경로입니다.
"""
from __future__ import annotations

import os
from pathlib import Path
import sys
from typing import Dict

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
ISAACSIM_DIR = SCENE_DIR.parent
GRADE_LIP_RGB = {"A": (0.76, 0.24, 0.18), "B": (0.82, 0.65, 0.14), "S": (0.40, 0.42, 0.46)}


def _forklift_usd(spec, out_dir: Path) -> str:
    """지게차 USD 참조 경로: 받아 둔 사본 (forklift_c/goal_nav/cache_forklift_c.py) 이 있으면 상대 경로, 없으면 NVIDIA 에셋 서버 주소."""
    cache = (SCENE_DIR / spec.usd_cache).resolve()
    if cache.is_file():
        return os.path.relpath(cache, out_dir)
    if not spec.usd_url:
        raise FileNotFoundError(f"Forklift C USD 가 없습니다: {cache}\n"
                                "  python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py 로 받거나 forklift.usd_url 을 적으세요")
    print(f"[intake_line] Forklift C 사본이 없어 NVIDIA 에셋 서버에서 참조합니다 (처음엔 느림): {spec.usd_url}\n"
          "  받아 두려면 python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py", flush=True)
    return spec.usd_url


def _place_root(robot, x: float, y: float, z: float, yaw_rad: float) -> None:
    """참조한 루트 prim 의 위치 · 방향 op 값만 바꿉니다 (op 순서를 지우면 원본의 크기 0.01 이 사라짐)."""
    import math

    from pxr import Gf, Sdf, UsdGeom

    ops = {op.GetOpName(): op for op in UsdGeom.Xformable(robot).GetOrderedXformOps()}
    translate, orient = ops.get("xformOp:translate"), ops.get("xformOp:orient")
    if translate is None or orient is None:
        raise RuntimeError(f"Forklift C 루트에 translate · orient op 가 없습니다 ({robot.GetPath()}: {sorted(ops)})")
    translate.Set(Gf.Vec3d(x, y, z))
    q = Gf.Quatd(math.cos(yaw_rad / 2.0), 0.0, 0.0, math.sin(yaw_rad / 2.0))
    if orient.GetAttr().GetTypeName() == Sdf.ValueTypeNames.Quatf:
        q = Gf.Quatf(float(q.GetReal()), Gf.Vec3f(*q.GetImaginary()))
    orient.Set(q)


def _door_colliders_off(stage, prim_path: str) -> int:
    """지게차가 지나는 문: 문짝 충돌체를 끔 (문은 그림으로만 열고 닫음)."""
    from pxr import Usd, UsdPhysics

    n = 0
    root = stage.GetPrimAtPath(prim_path)
    if not root or not root.IsValid():
        return 0
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            n += 1
    return n


def _kinematic(stage, path: str, deck: bool) -> None:
    """팔레트를 키네마틱으로 두고 충돌체를 끕니다. deck 이면 윗면만 켭니다 (그 위에 드럼이 섬)."""
    from pxr import Usd, UsdPhysics

    for prim in Usd.PrimRange(stage.GetPrimAtPath(path)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(bool(deck and (prim.GetName() == "deck" or prim.GetName().startswith("Deck_"))))


def build_pallet(stage, path: str, xy, base_z: float, spec, grade: str, *, deck: bool) -> float:
    """v2 그리퍼용 강철 팔레트를 만들고 윗면 높이를 돌려준다."""
    from . import steel_pallet_v2

    steel_pallet_v2.build_steel_pallet(stage, path, (float(xy[0]), float(xy[1])),
                                     float(base_z), mass=spec.pallet.mass_kg)
    _kinematic(stage, path, deck)
    return float(base_z) + steel_pallet_v2.HEIGHT



def attach_forklift_cell(stage, out_usd: Path, spec=None) -> Dict:
    """Forklift C 와 팔레트를 놓고 시설의 모형을 끕니다. 만든 것들을 돌려줍니다."""
    import math

    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    for path in (ISAACSIM_DIR, SCENE_DIR):
        if str(path) not in sys.path:
            sys.path.append(str(path))
    from forklift_c.goal_nav.forklift_c_model import origin_from_ref, spec_from_config
    from forklift_c.goal_nav.isaac_plant import prepare_usd

    from .forklift_cell import DOOR_GATES, home_pose, load_facility, load_spec, nav_config, stack_base_z
    from .palletizer_usd import CELL_PATH

    spec = spec or load_spec()
    cfg = load_facility()
    out_dir = Path(out_usd).resolve().parent
    hidden = []
    for path in spec.hide:
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            prim.SetActive(False)
            hidden.append(path)
    for prefix in spec.hide_prefix:                             # 이름 앞부분: /World/Facility/Pallets 아래, 경로면 그 부모 아래
        parent, name = prefix.rsplit("/", 1) if prefix.startswith("/") else ("/World/Facility/Pallets", prefix)
        root = stage.GetPrimAtPath(parent)
        if root and root.IsValid():
            for child in root.GetChildren():
                if child.GetName().startswith(name) and child.IsActive():
                    child.SetActive(False)
                    hidden.append(child.GetPath().pathString)
    for grade in ("A", "B"):                                     # 팔레타이저의 윗면 충돌체 대신 팔레트 윗면
        deck = f"{CELL_PATH}/Deck_{grade}"
        if stage.GetPrimAtPath(deck):
            stage.RemovePrim(deck)

    # Forklift C: 대기 자리 (기준점 P) 에서 USD 원점을 구해 둠
    ncfg = nav_config(spec, cfg)
    model = spec_from_config(ncfg)
    px, py, deg = home_pose(spec, cfg)
    heading = math.radians(deg)
    ox, oy = origin_from_ref(model, px, py, heading)
    if spec.vehicle == "forklift_b":                             # forklift_b 계획기의 대기 자리는 USD 원점 (robots.forklift_b.home_xy)
        ox, oy = px, py
    spawn_z = float((ncfg.get("vehicle") or {}).get("spawn_z_m", 0.02))
    UsdGeom.Xform.Define(stage, "/World/Robots")
    robot = stage.DefinePrim(spec.forklift_path, "Xform")
    robot.GetReferences().AddReference(_forklift_usd(spec, out_dir))
    if not stage.GetPrimAtPath(f"{spec.forklift_path}/body"):
        raise RuntimeError(f"Forklift C USD 를 불러오지 못했습니다 ({spec.forklift_path}). 네트워크가 없으면 "
                           "python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py 로 먼저 받아 두세요")
    _place_root(robot, ox, oy, spawn_z, heading)
    if spec.vehicle == "forklift_b":
        # forklift_b (ForkliftRig) 는 원본 USD 의 바퀴 구동 · 질량 그대로 튜닝됨: Forklift C 용 덮어쓰기 (prepare_usd) 는 하지 않고
        # ForkliftRig 가 생성할 때 입히는 포크 · 타이어 마찰만 입힘
        from forklift_b.forklift_rig import bind_forklift_friction_usd

        prepared = dict(vehicle="forklift_b", friction=bind_forklift_friction_usd(stage, spec.forklift_path))
    else:
        prepared = prepare_usd(stage, spec.forklift_path, ncfg)
    roots = [p for p in Usd.PrimRange(robot) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if not roots:
        raise RuntimeError(f"Forklift C USD 에 ArticulationRoot 가 없습니다 ({spec.forklift_path})")
    doors = {}
    for gate_id in spec.nav.get("open_doors", list(DOOR_GATES)):
        g = cfg["gates"].get(gate_id) or {}
        if g.get("prim_path"):
            doors[gate_id] = _door_colliders_off(stage, str(g["prim_path"]))

    # 팔레트: 적재 자리 두 장, 보충 스택
    UsdGeom.Xform.Define(stage, spec.pallets_path)
    zones = cfg["pallet_zones"]
    deck_top = {}
    for grade in ("A", "B"):
        zone = zones[f"load_{grade.lower()}"]
        deck_top[grade] = build_pallet(stage, f"{spec.pallets_path}/Load{grade}", zone["center_xy"],
                                       float(zone.get("floor_z_m", 0.0)), spec, grade, deck=True)
    stack = zones["arm1_pallet_stack"]
    count = int(stack.get("initial_count", 1))
    # 공급 벨트 그림은 충돌이 없고 시설의 받침 충돌체(Arm1PalletDeckCollider_*)는 숨기므로, ARM #1 픽업 자리에
    # 벨트 윗면 높이의 정적 받침을 둡니다 (보충 때 동적으로 바꾼 팔레트가 떨어지지 않게).
    support = UsdGeom.Cube.Define(stage, f"{spec.pallets_path}/SupplyPickupSupport")
    support.CreateSizeAttr(1.0)
    support.CreatePurposeAttr(UsdGeom.Tokens.guide)
    sup_z = stack_base_z(stack, spec, 0)
    support.AddTranslateOp().Set(Gf.Vec3d(float(stack["center_xy"][0]), float(stack["center_xy"][1]), sup_z - 0.01))
    support.AddScaleOp().Set(Gf.Vec3f(1.40, 1.40, 0.02))
    UsdPhysics.CollisionAPI.Apply(support.GetPrim())
    for level in range(count):
        build_pallet(stage, f"{spec.pallets_path}/Stack_{level:02d}", stack["center_xy"],
                     stack_base_z(stack, spec, level), spec, "S", deck=False)
    # 나무 텍스처를 상대 경로로 (build_4way_dynamic_pallet_usd 는 절대 경로로 적음)
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Robots/PalletLooks")):
        shader = UsdShade.Shader(prim)
        texture = shader.GetInput("file") if shader else None
        if texture and texture.Get() is not None and os.path.isabs(texture.Get().path):
            texture.Set(Sdf.AssetPath(os.path.relpath(texture.Get().path, out_dir)))
    root = stage.GetPrimAtPath(spec.pallets_path)
    root.CreateAttribute("intake:deckTopZ", Sdf.ValueTypeNames.Double, custom=True).Set(float(deck_top["A"]))
    root.CreateAttribute("intake:stackCount", Sdf.ValueTypeNames.Int, custom=True).Set(count)
    return dict(forklift=spec.forklift_path, articulation_root=roots[0].GetPath().pathString,
                home=[round(px, 3), round(py, 3), round(deg, 1)], origin=[round(ox, 3), round(oy, 3)], prepared=prepared,
                door_colliders_off=doors,
                docks={g: f"{spec.pallets_path}/Load{g}" for g in ("A", "B")}, deck_top_z=deck_top,
                stack=count, hidden=hidden)


def hide_storage_mockups(stage, spec=None) -> list:
    """forklift_b 전용: 청정·격리 저장 구역 뒷줄의 시설 모형 팔레트 · 충돌체 · 순찰 라벨을 끕니다 (vehicle != forklift_b 이면 무동작)."""
    from .forklift_cell import load_spec

    spec = spec or load_spec()
    if spec.vehicle != "forklift_b":
        return []
    off = []
    for path in (spec.nav.get("forklift_b") or {}).get("hide_storage_mockups") or ():
        prim = stage.GetPrimAtPath(str(path))
        if prim and prim.IsValid() and prim.IsActive():
            prim.SetActive(False)
            off.append(str(path))
    return off
