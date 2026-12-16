"""Isaac Sim 의 Forklift C 관절 구동 (Isaac Sim 파이썬에서만 import): 스테이지에 이미 있는 forklift_c.usd 에 붙습니다.

run_isaac.py 의 Plant 와 같은 방식입니다 (루트 자세를 그대로 읽음 = 위치를 안다고 가정).
  조향  자전거 조향각을 애커먼으로 두 뒷바퀴 rotator 관절 위치 목표에 나눔 (forklift_c_model.steer_joint_targets)
  구동  기준점 P 속도 (PID) 를 바퀴마다 각속도 목표로 (forklift_c_model.wheel_rates, forklift_c.drive_wheels)
  리프트 lift_joint 위치 목표
관절 이득은 initialize() 에서 set_gains 로 넣습니다 (run_isaac.py 와 같은 값: forklift_c.drive_kd · steer_kp · lift_kp ...).
바퀴 구동을 force 형으로 바꾸고 몸체 · 리프트 질량을 덮어쓰는 일은 USD 를 만들 때 합니다 (prepare_usd).
"""
from __future__ import annotations

import math
from typing import Dict, Tuple

from forklift_c.goal_nav import nav_config  # noqa: F401  (sys.path: isaacsim/scene)
from forklift_c.goal_nav.forklift_c_model import (
    FRONT_WHEELS, JOINTS, REAR_WHEELS, bicycle_steer_from_joints, ref_from_origin, spec_from_config, steer_joint_targets,
    wheel_rates,
)
from forklift_nav.speed_pid import pid_from_config
from forklift_b.path_tracking.vehicle_model import VehicleState, wrap_pi

WHEELS = FRONT_WHEELS + REAR_WHEELS


def prepare_usd(stage, prim_path: str, cfg: Dict) -> Dict:
    """지금 편집 중인 레이어에: 바퀴 구동을 force 형으로, 몸체 · 리프트 질량을 config 값으로 (run_isaac.open_scene 과 같음)."""
    from pxr import UsdPhysics

    fc = cfg.get("forklift_c") or {}
    drives, masses = [], {}
    for key in WHEELS:
        j = stage.GetPrimAtPath(f"{prim_path}/{JOINTS[key]}")
        if j and j.IsValid():
            UsdPhysics.DriveAPI.Apply(j, "angular").CreateTypeAttr().Set("force")
            drives.append(JOINTS[key])
    for link, mass in (fc.get("mass_kg") or {}).items():
        prim = stage.GetPrimAtPath(f"{prim_path}/{link}")
        if prim and prim.IsValid():
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(float(mass))
            masses[link] = float(mass)
    return dict(force_drives=drives, mass_kg=masses)


class ForkliftCPlant:
    def __init__(self, prim_path: str, cfg: Dict, *, name: str = "intake_forklift_c"):
        import numpy as np
        from isaacsim.core.prims import SingleArticulation

        self.np = np
        self.cfg = cfg
        self.spec = spec_from_config(cfg)
        self.pid = pid_from_config(cfg)
        self.art = SingleArticulation(prim_path=prim_path, name=name)
        self.art.initialize()
        self.idx = {k: int(self.art.get_dof_index(n)) for k, n in JOINTS.items()}
        fc = cfg.get("forklift_c") or {}
        view = self.art._articulation_view
        drive_all = str(fc.get("drive_wheels", "front")).lower() == "all"
        kd = float(fc.get("drive_kd", 2.0e5))
        view.set_gains(kps=np.zeros((1, len(WHEELS))),
                       kds=np.array([[kd if (k in FRONT_WHEELS or drive_all) else 0.0 for k in WHEELS]]),
                       joint_indices=np.array([self.idx[k] for k in WHEELS]))
        view.set_gains(kps=np.full((1, 2), float(fc.get("steer_kp", 1.0e7))), kds=np.full((1, 2), float(fc.get("steer_kd", 1.0e3))),
                       joint_indices=np.array([self.idx["steer_left"], self.idx["steer_right"]]))
        view.set_gains(kps=np.array([[float(fc.get("lift_kp", 1.0e6))]]), kds=np.array([[float(fc.get("lift_kd", 1.0e4))]]),
                       joint_indices=np.array([self.idx["lift"]]))
        self.last: VehicleState = None
        self.q_steer: Tuple[float, float] = (0.0, 0.0)
        self.lift_q = 0.0
        self.origin = (0.0, 0.0, 0.0)

    def state(self) -> VehicleState:
        from isaacsim.core.utils.rotations import quat_to_euler_angles

        pos, quat = self.art.get_world_pose()
        heading = wrap_pi(float(quat_to_euler_angles(quat)[2]))
        self.origin = (float(pos[0]), float(pos[1]), heading)
        px, py = ref_from_origin(self.spec, float(pos[0]), float(pos[1]), heading)
        vel = self.art.get_linear_velocity()
        v = float(vel[0]) * math.cos(heading) + float(vel[1]) * math.sin(heading)
        q = self.art.get_joint_positions()
        self.q_steer = (float(q[self.idx["steer_left"]]), float(q[self.idx["steer_right"]]))
        self.lift_q = float(q[self.idx["lift"]])
        self.last = VehicleState(px, py, heading, v, bicycle_steer_from_joints(self.spec, *self.q_steer))
        return self.last

    def apply(self, v_ref: float, steer_cmd: float, lift_target: float, dt: float) -> None:
        from isaacsim.core.utils.types import ArticulationAction

        np = self.np
        st = self.last or self.state()
        v_cmd = self.pid.update(v_ref, st.v, 0.0, dt)
        tl, tr = steer_joint_targets(self.spec, steer_cmd)
        rates = wheel_rates(self.spec, v_cmd, st.steer, *self.q_steer)
        self.art.apply_action(ArticulationAction(joint_positions=np.array([tl, tr, float(lift_target)]),
                                                 joint_indices=np.array([self.idx["steer_left"], self.idx["steer_right"],
                                                                         self.idx["lift"]])))
        self.art.apply_action(ArticulationAction(joint_velocities=np.array([rates[k] for k in WHEELS]),
                                                 joint_indices=np.array([self.idx[k] for k in WHEELS])))
