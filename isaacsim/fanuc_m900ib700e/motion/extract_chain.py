"""Extract the FANUC M-900iB/700E kinematic chain from the robot USD into JSON (usd-core only, no Isaac)."""
import argparse
import json
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics

ROBOT_DIR = Path(__file__).resolve().parents[1]   # isaacsim/fanuc_m900ib700e
DEFAULT_OUT = ROBOT_DIR / "assets/kinematics/fanuc_m900ib700e_chain.json"
JOINT_NAMES = ["J1", "J2", "J3", "J4", "J5", "J6"]


def _quat(q):
    im = q.GetImaginary()
    return [float(q.GetReal()), float(im[0]), float(im[1]), float(im[2])]


def _vec(v):
    return [float(v[0]), float(v[1]), float(v[2])]


def _xf(m):
    m = Gf.Matrix4d(m).RemoveScaleShear()
    return {"pos": _vec(m.ExtractTranslation()), "rot": _quat(m.ExtractRotationQuat())}


def _target_name(rel):
    targets = rel.GetTargets()
    if not targets:
        raise RuntimeError(f"relationship {rel.GetPath()} has no target")
    return targets[0].name


def extract(usd_path):
    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        raise RuntimeError(f"cannot open {usd_path}")
    joints = {}
    for prim in stage.Traverse():
        if prim.GetName() in JOINT_NAMES and prim.IsA(UsdPhysics.RevoluteJoint):
            joints[prim.GetName()] = prim
    missing = [n for n in JOINT_NAMES if n not in joints]
    if missing:
        raise RuntimeError(f"missing revolute joints: {missing}")

    out_joints = []
    for name in JOINT_NAMES:
        prim = joints[name]
        j = UsdPhysics.RevoluteJoint(prim)
        vel_attr = prim.GetAttribute("physxJoint:maxJointVelocity")
        vel = vel_attr.Get() if vel_attr and vel_attr.HasValue() else None
        out_joints.append({
            "name": name,
            "parent": _target_name(j.GetBody0Rel()),
            "child": _target_name(j.GetBody1Rel()),
            "axis": str(j.GetAxisAttr().Get()),
            "local_pos0": _vec(j.GetLocalPos0Attr().Get()),
            "local_rot0": _quat(j.GetLocalRot0Attr().Get()),
            "local_pos1": _vec(j.GetLocalPos1Attr().Get()),
            "local_rot1": _quat(j.GetLocalRot1Attr().Get()),
            "lower_deg": float(j.GetLowerLimitAttr().Get()),
            "upper_deg": float(j.GetUpperLimitAttr().Get()),
            "max_vel_deg_s": None if vel is None else float(vel),
        })

    cache = UsdGeom.XformCache()
    by_name = {}
    for prim in stage.Traverse():
        by_name.setdefault(prim.GetName(), prim)
    base = by_name[out_joints[0]["parent"]]
    j6 = by_name[out_joints[-1]["child"]]
    ee = by_name["ee_link"]
    base_world = cache.GetLocalToWorldTransform(base)
    rel = cache.GetLocalToWorldTransform(ee) * cache.GetLocalToWorldTransform(j6).GetInverse()

    return {
        "model": "m900ib700e",
        "source_usd": str(usd_path),
        "note": "values are read from the Isaac 6.0 official asset via usd-core",
        "base_world": _xf(base_world),
        "joints": out_joints,
        "ee_in_j6": _xf(rel),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--usd", required=True)
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    a = ap.parse_args()
    data = extract(a.usd)
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(data, indent=2) + "\n")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
