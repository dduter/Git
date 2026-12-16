"""ARM #1 · ARM #2 (FANUC M-900iB/700E) 의 IK 를 Isaac Sim 의 Lula (lula.compute_ik_ccd) 로 풉니다.

fanuc_m900ib700e/motion/kinematics.py 가 쓰는 관절 사슬 JSON (USD 에서 뽑은 관절 자리 · 축 · 한계) 으로 URDF 와 Lula 로봇 설명을
메모리에서 만들고 (파일을 만들지 않음), kinematics.ik_down 과 같은 조건으로 풉니다: 공구 바깥축이 세계 -z, 공구 x 축이 yaw 방향,
q0 에서 시작. install(K) 는 그 프로세스의 K.ik_down 을 바꿔 계획기 (facility_arm_controller 의 _ik_local, K.line_down) 가 Lula 로
풀게 합니다. kinematics.py · facility_arm_controller.py 는 바꾸지 않습니다.

Lula 는 q0 에서 한 번만 내려갑니다 (max_num_descents 1: 무작위 시작점으로 다른 자세 가지로 건너뛰지 않게). 답은 K 의 정기구학
(USD 규약) 으로 다시 재어 K 의 허용치 (위치 tol_m, 자세 0.05 도) 안이면 그대로 쓰고, 조금 모자라면 그 답에서 K 의 DLS 로 마저
맞춥니다. Lula 가 못 풀면 K 의 DLS 로 처음부터 풉니다. 몇 번씩 그랬는지는 STATS 에 셉니다.

Lula 는 Isaac Sim 의 파이썬(3.11) 에서만 불러옵니다 (exts/isaacsim.robot_motion.lula/pip_prebundle). 없으면 install 이 None 을
돌려주고 K 는 그대로 둡니다.
"""
from __future__ import annotations

import importlib
import math
import os
from pathlib import Path
import sys
import threading
from typing import Dict

import numpy as np

EE_FRAME = "ee_link"
ROOT_LINK = "world_base"
ROT_TOL_DEG = 0.05                      # kinematics._dls 의 자세 허용치
STATS = dict(calls=0, lula=0, refined=0, fallback=0)
_lock = threading.Lock()


# ---------------------------------------------------------------------- Lula 불러오기
def find_lula():
    """lula 모듈 (Isaac Sim 의 확장 폴더에서). 못 찾으면 None."""
    try:
        return importlib.import_module("lula")
    except Exception:
        pass
    if sys.version_info[:2] != (3, 11):
        return None
    roots = [os.environ.get(name) for name in ("ISAAC_SIM_ROOT", "ISAACSIM_PATH", "ISAAC_PATH")]
    roots.append(str(Path(sys.prefix).resolve().parents[1]))      # <Isaac Sim>/kit/python -> <Isaac Sim>
    for root in roots:
        if not root:
            continue
        folder = Path(root) / "exts" / "isaacsim.robot_motion.lula" / "pip_prebundle"
        if (folder / "lula").exists() or any(folder.glob("lula*.so")):
            sys.path.append(str(folder))
            try:
                return importlib.import_module("lula")
            except Exception:
                sys.path.remove(str(folder))
    return None


# ---------------------------------------------------------------------- 사슬 JSON -> URDF
def _quat_to_mat(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _T(pos, quat) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = _quat_to_mat(quat)
    T[:3, 3] = np.asarray(pos, dtype=float)
    return T


def _rpy(R: np.ndarray):
    """URDF rpy (R = Rz(yaw) Ry(pitch) Rx(roll))."""
    sy = -float(R[2, 0])
    if abs(sy) < 1.0 - 1e-9:
        return math.atan2(R[2, 1], R[2, 2]), math.asin(sy), math.atan2(R[1, 0], R[0, 0])
    pitch = math.copysign(math.pi / 2.0, sy)                       # 짐벌 잠김: roll 을 0 으로
    return 0.0, pitch, math.atan2(-R[0, 1], R[1, 1])


def _origin(T: np.ndarray) -> str:
    xyz = " ".join(f"{float(v):.9f}" for v in T[:3, 3])
    rpy = " ".join(f"{float(v):.12f}" for v in _rpy(T[:3, :3]))
    return f'<origin xyz="{xyz}" rpy="{rpy}"/>'


AXES = {"X": "1 0 0", "Y": "0 1 0", "Z": "0 0 1"}


def chain_urdf(chain: Dict) -> str:
    """USD 규약 (child = parent · T(pos0, rot0) · R(axis, q) · T(pos1, rot1)^-1) 을 URDF 로: T(pos1, rot1)^-1 을 다음 관절의 자리로 넘깁니다."""
    names = [ROOT_LINK, "robot_base"] + [j["child"] for j in chain["joints"]] + [EE_FRAME]
    links = "".join(f'  <link name="{n}"/>\n' for n in names)
    joints = [f'  <joint name="base_mount" type="fixed"><parent link="{ROOT_LINK}"/><child link="robot_base"/>'
              f'{_origin(_T(chain["base_world"]["pos"], chain["base_world"]["rot"]))}</joint>\n']
    carry, parent = np.eye(4), "robot_base"
    for j in chain["joints"]:
        origin = carry @ _T(j["local_pos0"], j["local_rot0"])
        joints.append(
            f'  <joint name="{j["name"]}" type="revolute"><parent link="{parent}"/><child link="{j["child"]}"/>{_origin(origin)}'
            f'<axis xyz="{AXES[j["axis"]]}"/><limit lower="{math.radians(j["lower_deg"]):.9f}" '
            f'upper="{math.radians(j["upper_deg"]):.9f}" effort="10000" '
            f'velocity="{math.radians(j.get("max_vel_deg_s", 90.0)):.6f}"/></joint>\n')
        carry, parent = np.linalg.inv(_T(j["local_pos1"], j["local_rot1"])), j["child"]
    joints.append(f'  <joint name="ee_fixed" type="fixed"><parent link="{parent}"/><child link="{EE_FRAME}"/>'
                  f'{_origin(carry @ _T(chain["ee_in_j6"]["pos"], chain["ee_in_j6"]["rot"]))}</joint>\n')
    return f'<?xml version="1.0"?>\n<robot name="{chain.get("model", "fanuc")}">\n{links}{"".join(joints)}</robot>\n'


def robot_description(chain: Dict) -> str:
    names = [j["name"] for j in chain["joints"]]
    n = len(names)
    return ("api_version: 1.0\n"
            f"cspace: [{', '.join(names)}]\n"
            f"root_link: {ROOT_LINK}\n"
            f"default_q: [{', '.join(['0.0'] * n)}]\n"
            f"acceleration_limits: [{', '.join(['10.0'] * n)}]\n"
            f"jerk_limits: [{', '.join(['10000.0'] * n)}]\n")


# ---------------------------------------------------------------------- 풀기
class LulaIk:
    """사슬 하나의 Lula 로봇과 IK 설정."""

    def __init__(self, chain: Dict, lula):
        self.lula = lula
        self.robot = lula.load_robot_from_memory(robot_description(chain), chain_urdf(chain))
        self.kinematics = self.robot.kinematics()
        self.names = [j["name"] for j in chain["joints"]]
        self.lo = np.radians([j["lower_deg"] for j in chain["joints"]])
        self.up = np.radians([j["upper_deg"] for j in chain["joints"]])
        self.config = config = lula.CyclicCoordDescentIkConfig()
        # q0 에서 한 번만 내려가고 (다른 자세 가지로 건너뛰지 않게), BFGS 를 K 의 허용치까지 끝까지 돌립니다.
        # 계획 10 개의 IK 800 번으로 맞춘 값: 기본값이면 302 번, 이 값이면 798 번을 Lula 가 풂 (0.7 ms/번, K 의 DLS 1.2 ms/번)
        config.max_num_descents = 1
        config.bfgs_max_iterations = 400
        config.bfgs_gradient_norm_termination = 1e-14
        config.bfgs_gradient_norm_termination_coarse_scale_factor = 1.0
        config.bfgs_cspace_limit_biasing = lula.CyclicCoordDescentIkConfig.CSpaceLimitBiasing.DISABLE
        config.bfgs_orientation_weight = 1000.0

    def frame(self, q_rad) -> np.ndarray:
        pose = self.kinematics.pose(np.asarray(q_rad, dtype=np.float64), EE_FRAME)
        T = np.eye(4)
        T[:3, :3] = np.asarray(pose.rotation.matrix())
        T[:3, 3] = np.asarray(pose.translation).reshape(3)
        return T

    def solve(self, p_d, R_d, q0_rad, tol_m: float):
        lula = self.lula
        config = self.config
        config.position_tolerance = float(tol_m) * 0.5
        config.orientation_tolerance = math.sqrt(2.0 * (1.0 - math.cos(math.radians(ROT_TOL_DEG) * 0.5)))
        config.cspace_seeds = [np.clip(np.asarray(q0_rad, dtype=np.float64), self.lo, self.up)]
        target = lula.Pose3(lula.Rotation3(np.asarray(R_d, dtype=np.float64)), np.asarray(p_d, dtype=np.float64))
        result = lula.compute_ik_ccd(self.kinematics, target, EE_FRAME, config)
        return np.asarray(result.cspace_position, dtype=float), bool(result.success)


_SOLVERS: Dict[tuple, LulaIk] = {}


def _key(chain: Dict) -> tuple:
    return (chain.get("model"), tuple(chain["base_world"]["pos"]), tuple(chain["ee_in_j6"]["pos"]),
            tuple((j["name"], j["axis"], tuple(j["local_pos0"]), tuple(j["local_rot0"]), tuple(j["local_pos1"]),
                   tuple(j["local_rot1"]), j["lower_deg"], j["upper_deg"]) for j in chain["joints"]))


def install(K, lula=None):
    """K (fanuc_m900ib700e/motion/kinematics 모듈) 의 ik_down 을 Lula 로 바꿉니다. Lula 가 없으면 None (K 는 그대로)."""
    lula = lula or find_lula()
    if lula is None:
        return None
    if getattr(K.ik_down, "_lula", False):
        return lula
    dls = K.ik_down

    def ik_down(chain, target_xyz, yaw_deg=0.0, q0_deg=None, tol_m=1e-4, max_iter=300):
        with _lock:
            STATS["calls"] += 1
            key = _key(chain)
            solver = _SOLVERS.get(key)
            if solver is None:
                solver = _SOLVERS[key] = LulaIk(chain, lula)
        q0_deg = q0_deg or {}
        lo_deg = np.array([j["lower_deg"] for j in chain["joints"]], dtype=float)
        up_deg = np.array([j["upper_deg"] for j in chain["joints"]], dtype=float)
        q0 = np.radians(np.clip(np.array([q0_deg.get(j["name"], 0.0) for j in chain["joints"]], dtype=float), lo_deg, up_deg))
        p_d = np.asarray(target_xyz, dtype=float)
        R_d = K._target_rot(chain, yaw_deg)
        try:
            q, ok = solver.solve(p_d, R_d, q0, tol_m)
        except Exception:
            q, ok = None, False
        if ok:
            err = K._pose_err(chain, q, p_d, R_d)
            if float(np.linalg.norm(err[:3])) < tol_m and float(np.linalg.norm(err[3:])) < math.radians(ROT_TOL_DEG):
                STATS["lula"] += 1
                return {j["name"]: float(math.degrees(v)) for j, v in zip(chain["joints"], q)}
            try:                                                 # 거의 맞음: 그 답에서 K 의 DLS 로 마저
                answer = dls(chain, target_xyz, yaw_deg=yaw_deg, tol_m=tol_m, max_iter=max_iter,
                             q0_deg={j["name"]: float(math.degrees(v)) for j, v in zip(chain["joints"], q)})
                STATS["refined"] += 1
                return answer
            except ValueError:
                pass
        STATS["fallback"] += 1
        return dls(chain, target_xyz, yaw_deg=yaw_deg, q0_deg=q0_deg, tol_m=tol_m, max_iter=max_iter)

    ik_down._lula = True
    ik_down._dls = dls
    K.ik_down = ik_down
    return lula


def uninstall(K) -> None:
    if getattr(K.ik_down, "_lula", False):
        K.ik_down = K.ik_down._dls
