"""스테이지에 올린 200L 밴드 드럼(assets/drum_overpack_band/assets_drums_packs.usd)에 파손을 적용합니다.

    apply_damage(stage, "/World/Drum", "crushed_top", seed=3, face_deg=40)
    reset_damage(stage, "/World/Drum")          # 에셋 원래 모양으로
    get_damage(stage, "/World/Drum")            # "crushed_top" / "none"

drum_dent.py 와 같은 방식입니다: 에셋 파일은 그대로 두고 씬(현재 편집 대상 레이어)에서 점 위치만 덮어씁니다.
다른 점은 몸체뿐 아니라 덮개 · 밴드 · 바닥 · 러그 · 라벨까지 모두 함께 변형한다는 것과, 몸체 메시를 한 번 세분해서
(면 4 배) 주름이 보이게 한다는 것입니다. 그래서 한 드럼에 drum_dent.dent_drum 과 함께 쓰지 않습니다.
둥근 찌그러짐은 여기의 "dents" 로 만듭니다.

충돌체도 같은 식으로 찌그러뜨립니다 (collision=True, 기본): 에셋의 충돌체 여섯 개(Collision/Body, Top, Chime, Ring1~3)를
이 레이어에서 끄고, drum_damage.collision_pieces 가 나눈 볼록 조각들을 Collision/Damage/Piece_NNN 에 만듭니다 (보이지 않는
메시 + convexHull, 원래 충돌체와 같은 물리 재질). reset_damage 는 조각을 지우고 원래 충돌체를 다시 켭니다.
"""
from __future__ import annotations

from pathlib import Path
import sys
from typing import Dict, List, Optional

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from . import drum_damage as dd

_DRUM_DIR = Path(__file__).resolve().parents[1] / "assets" / "drum_overpack_band"
if str(_DRUM_DIR) not in sys.path:
    sys.path.insert(0, str(_DRUM_DIR))
import drum_dent  # noqa: E402  (법선 계산과 drum:defect 기록을 같은 방식으로 하려고 씁니다)

KIND_ATTR = "drum:damage_kind"          # 파손 종류. drum:defect 는 drum_dent 와 맞춰 "dented"/"none" 만 씁니다
SEED_ATTR = "drum:damage_seed"
FACE_ATTR = "drum:damage_face_deg"
_SHAPE_ATTRS = ("points", "normals", "extent", "faceVertexCounts", "faceVertexIndices", "primvars:st")
COLLIDERS = ("Body", "Top", "Chime", "Ring1", "Ring2", "Ring3")     # 에셋의 충돌체 (make_drum_assets.py)
DAMAGE_COLLISION = "Collision/Damage"                                # 찌그러진 충돌체 조각을 두는 곳


def _drum(stage, drum_path):
    prim = stage.GetPrimAtPath(drum_path)
    if not prim.IsValid():
        raise ValueError(f"드럼을 찾을 수 없음: {drum_path}")
    data = prim.GetCustomDataByKey("drum")
    if not data:
        raise ValueError(f"{drum_path} 는 assets_drums_packs.usd 의 드럼이 아님 (customData 'drum' 없음)")
    if abs(data["radius"] - dd.SHAPE.radius) > 1e-4 or abs(data["height"] - dd.SHAPE.height) > 1e-4:
        raise ValueError(
            f"드럼 제원이 drum_damage.DrumShape 와 다릅니다 (에셋 반지름 {data['radius']}, 높이 {data['height']}). "
            "make_drum_assets.py 를 고쳤다면 DrumShape 도 맞추세요."
        )
    return prim, data


def _meshes(prim) -> List[Usd.Prim]:
    """보이는 메시 전부 (몸체, 바닥, 덮개 · 밴드, 러그, 라벨). 충돌체는 빼고."""
    collision = prim.GetPath().AppendChild("Collision")
    return [p for p in Usd.PrimRange(prim) if p.IsA(UsdGeom.Mesh) and not p.GetPath().HasPrefix(collision)]


def _base(attr):
    """씬에서 덮어쓴 값을 무시하고 에셋 파일에 적힌 값을 읽습니다 (가장 약한 쪽)."""
    for spec in reversed(attr.GetPropertyStack(Usd.TimeCode.Default())):
        if spec.default is not None:
            return np.array(spec.default)
    return np.array(attr.Get())


def _to_drum(mesh_prim, drum_prim):
    """메시 좌표 -> 드럼 좌표 4x4 (행 벡터 관례: p_drum = p_mesh @ M)."""
    time = Usd.TimeCode.Default()
    mesh_world = UsdGeom.Xformable(mesh_prim).ComputeLocalToWorldTransform(time)
    drum_world = UsdGeom.Xformable(drum_prim).ComputeLocalToWorldTransform(time)
    return np.array(mesh_world * drum_world.GetInverse())


def _transform(points, matrix):
    return (np.c_[points, np.ones(len(points))] @ matrix)[:, :3]


def reset_damage(stage, drum_path) -> None:
    """이 모듈이 덮어쓴 모양을 지워 에셋 원래 모양으로 되돌립니다."""
    prim, _ = _drum(stage, drum_path)
    layer = stage.GetEditTarget().GetLayer()
    for mesh_prim in _meshes(prim):
        for name in _SHAPE_ATTRS:
            spec = layer.GetAttributeAtPath(mesh_prim.GetPath().AppendProperty(name))
            if spec is not None:
                spec.ClearDefaultValue()
    _reset_collision(stage, prim)
    _record(prim, "none", -1, 0.0)


def _reset_collision(stage, prim) -> None:
    """찌그러진 충돌체 조각을 지우고 에셋의 충돌체를 다시 켭니다."""
    damage = prim.GetPath().AppendPath(DAMAGE_COLLISION)
    if stage.GetPrimAtPath(damage):
        stage.RemovePrim(damage)
    for name in COLLIDERS:
        collider = stage.GetPrimAtPath(prim.GetPath().AppendPath(f"Collision/{name}"))
        if collider:
            collider.ClearActive()


def _apply_collision(stage, prim, params) -> int:
    """파손 매개변수로 찌그러진 충돌체 조각들을 만들고 에셋의 충돌체를 끕니다. 만든 조각 수를 돌려줍니다."""
    body = stage.GetPrimAtPath(prim.GetPath().AppendPath("Collision/Body"))
    material = None
    if body:
        material, _ = UsdShade.MaterialBindingAPI(body).ComputeBoundMaterial("physics")
    pieces = dd.collision_pieces(params)
    root = prim.GetPath().AppendPath(DAMAGE_COLLISION)
    root_prim = UsdGeom.Xform.Define(stage, root).GetPrim()
    if material:
        UsdShade.MaterialBindingAPI.Apply(root_prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, "physics")
    faces = {}
    for n, piece in enumerate(pieces):
        key = (piece["n_theta"], piece["n_z"])
        if key not in faces:
            counts, indices = dd.piece_faces(*key)
            faces[key] = (Vt.IntArray.FromNumpy(counts.astype(np.int32)), Vt.IntArray.FromNumpy(indices.astype(np.int32)))
        points = piece["points"]
        mesh = UsdGeom.Mesh.Define(stage, root.AppendChild(f"Piece_{n:03d}"))
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
        mesh.CreateFaceVertexCountsAttr(faces[key][0])
        mesh.CreateFaceVertexIndicesAttr(faces[key][1])
        mesh.CreateExtentAttr([Gf.Vec3f(*points.min(0)), Gf.Vec3f(*points.max(0))])
        mesh.CreateVisibilityAttr(UsdGeom.Tokens.invisible)          # 화면 · 카메라에는 안 보임 (물리 계산만)
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    for name in COLLIDERS:
        collider = stage.GetPrimAtPath(prim.GetPath().AppendPath(f"Collision/{name}"))
        if collider:
            collider.SetActive(False)
    return len(pieces)


def _record(prim, kind, seed, face_deg):
    prim.CreateAttribute(KIND_ATTR, Sdf.ValueTypeNames.String, custom=True).Set(kind)
    prim.CreateAttribute(SEED_ATTR, Sdf.ValueTypeNames.Int, custom=True).Set(int(seed))
    prim.CreateAttribute(FACE_ATTR, Sdf.ValueTypeNames.Float, custom=True).Set(float(face_deg))
    drum_dent._record(prim, "none" if kind == "none" else "dented", seed)


def get_damage(stage, drum_path) -> str:
    """기록된 파손 종류 (없으면 "none")."""
    attr = stage.GetPrimAtPath(drum_path).GetAttribute(KIND_ATTR)
    return attr.Get() if attr and attr.HasValue() else "none"


def apply_damage(stage, drum_path, kind: str, seed: Optional[int] = None, face_deg: Optional[float] = None, *,
                 count: Optional[int] = None, spread_deg: float = 60.0, subdivide: int = 1, collision: bool = True) -> Dict:
    """드럼을 파손시킵니다. 이전에 적용한 파손은 지우고 새로 만듭니다.

    kind       drum_damage.KINDS 중 하나
    seed       같은 숫자면 같은 모양. None 이면 매번 다름
    face_deg   파손이 향하는 방위 (드럼 좌표, 도). None 이면 라벨 방향
    count      dents 의 찌그러짐 개수
    subdivide  몸체 메시를 세분하는 횟수 (0 = 에셋 그대로)
    collision  충돌체도 같은 모양으로 찌그러뜨림 (False 면 충돌체는 정상 드럼 그대로)

    매개변수와 가장 크게 움직인 거리(mm), 충돌체 조각 수를 담은 기록을 돌려줍니다.
    """
    prim, data = _drum(stage, drum_path)
    if face_deg is None:
        face_deg = float(data.get("label_face_deg", 0.0))
    params = dd.sample_params(kind, seed, face_deg, count=count, spread_deg=spread_deg)
    reset_damage(stage, drum_path)
    shell_path = prim.GetPath().AppendPath(data.get("shell", "Visual/Shell"))

    max_move = 0.0
    for mesh_prim in _meshes(prim):
        mesh = UsdGeom.Mesh(mesh_prim)
        points = _base(mesh.GetPointsAttr()).astype(float)
        normals = _base(mesh.GetNormalsAttr()).astype(float)
        counts = _base(mesh.GetFaceVertexCountsAttr()).astype(np.int64)
        indices = _base(mesh.GetFaceVertexIndicesAttr()).astype(np.int64)
        st = UsdGeom.PrimvarsAPI(mesh_prim).GetPrimvar("st")
        refined = False
        if mesh_prim.GetPath() == shell_path and subdivide > 0 and (counts == 4).all():
            uvs = _base(st.GetAttr()).astype(float)
            quads = indices.reshape(-1, 4)
            for _ in range(int(subdivide)):
                points, normals, uvs, quads = dd.subdivide_quads(points, normals, uvs, quads)
            counts, indices, refined = np.full(len(quads), 4, np.int64), quads.reshape(-1), True

        to_drum = _to_drum(mesh_prim, prim)
        in_drum = _transform(points, to_drum)
        moved = dd.deform(in_drum, params)
        max_move = max(max_move, float(np.linalg.norm(moved - in_drum, axis=1).max()))
        new_points = _transform(moved, np.linalg.inv(to_drum))
        new_normals = drum_dent.compute_normals(new_points, normals, counts, indices)

        mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(new_points.astype(np.float32)))
        mesh.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(new_normals.astype(np.float32)))
        mesh.GetExtentAttr().Set([Gf.Vec3f(*new_points.min(0)), Gf.Vec3f(*new_points.max(0))])
        if refined:
            mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(counts.astype(np.int32)))
            mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(indices.astype(np.int32)))
            st.GetAttr().Set(Vt.Vec2fArray.FromNumpy(uvs.astype(np.float32)))

    _record(prim, kind, params["seed"], face_deg)
    pieces = 0
    if collision:
        try:
            pieces = _apply_collision(stage, prim, params)
        except Exception as exc:                        # 겉모양은 찌그러진 채로 두고, 충돌체는 정상 드럼으로 되돌림
            _reset_collision(stage, prim)
            raise RuntimeError(f"찌그러진 충돌체를 만들지 못해 정상 충돌체를 씀: {exc!r}") from exc
    report = dd.describe(params)
    report["max_displacement_mm"] = round(1000.0 * max_move, 1)
    report["collision_pieces"] = pieces
    return report
