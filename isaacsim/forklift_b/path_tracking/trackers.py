"""경로 추종 제어기: Pure Pursuit 와 Stanley (Forklift B 뒷바퀴 조향에 맞춘 꼴).

두 제어기는 같은 틀(PathTracker)을 씁니다.
  - 구간(전진/후진)마다 따라가고, 구간 끝에서 멈춘 뒤(STOP) 다음 구간의 조향을 먼저 맞추고(ALIGN) 출발합니다.
  - 속도 명령은 두 제어기가 같습니다: 기준점 P 의 가장 가까운 표본의 v_ref (min_mps 이상) x 방향.
  - 조향 명령은 조향 한계로 자르고 조향 속도 한계로 바꿉니다.
제어기마다 다른 것은 조향각을 정하는 법뿐입니다 (Pure Pursuit · Stanley · LQI).

Pure Pursuit (기준점 = 고정 축 가운데 P)
  앞보기 거리 Ld = clip(Ld_min + k_v |v|, Ld_min, Ld_max), 경로 위 P 에서 호 길이 Ld 앞의 점을 목표로
  진행 방향과 목표 사이 각 alpha, kappa = 2 sin(alpha) / d, delta = dir * atan(L kappa)
  (경로 끝을 넘으면 끝 접선을 따라 늘린 점). 방향 오차는 직접 쓰지 않고 경로 모양으로 따라감.

Stanley (기준점 = 진행 방향으로 앞선 축)
  전진(포크 쪽): 조향 바퀴가 뒤에서 끌려가므로 P 에서 L 만큼 앞의 가상 앞축 C = P + L h 를 씁니다.
                 C 의 속도 방향은 정확히 heading + delta 라서 원래 Stanley 의 오차 식이 그대로 성립합니다.
  후진: 진행 방향으로 앞선 실제 조향 바퀴 C = P - L h. 진행 방향 기준 조향은 -delta.
  delta_travel = k_h * psi_e - atan(k e / (k_soft + |v|)),  delta = dir * delta_travel
  psi_e = 경로 진행 방향 - 지게차 진행 방향, e = C 의 옆 오차 (경로 진행 방향의 왼쪽 +).

LQI (기준점 = 고정 축 가운데 P, LQR + 곡률 앞먹임 + 옆 오차 적분, 속도별 이득)
  진행 방향 기준 오차 e (P 의 옆, 왼쪽 +), psi (지게차 진행 방향 - 경로 진행 방향), w = 실제 진행 곡률 - 경로 곡률
  (실제 진행 곡률 c = tan(dir delta) / L). 호 길이 s 를 독립 변수로 쓰면 모델이 속도와 거의 무관합니다:
    dz/ds = e,  de/ds = psi,  dpsi/ds = w,  dw/ds = (w_cmd - w) / (u tau)      (u = |v|, tau = 조향 1 차 지연)
  z 는 옆 오차의 거리 적분이라 멈춰 있을 때는 쌓이지 않습니다. 이산화 (ds = u dt) 한 모델로 LQR 이득 K(u) 를 속도 격자마다
  풀어 두고 보간합니다. c_cmd = kappa(앞보기) - K [z, e, psi, w],  delta = dir * atan(L c_cmd).
  적분항은 일정한 외란 (조향 치우침 · 미끄럼 · 기운 차체) 을 메워 정상 상태 옆 오차를 0 으로 만듭니다. Stanley 는 비례 제어라
  일정한 외란을 오차를 남긴 채로만 버팁니다.

MPC (기준점 P, 외란 추정을 넣은 offset-free LTV-MPC)
  상태 [e, psi, c] (c = 실제 진행 곡률), 입력 u = 곡률 명령. 호 길이 모델
    de/ds = psi + d_e,  dpsi/ds = c - kappa(s) + d_psi,  dc/ds = (u + d_c - c) / (|v| tau)
  를 앞 N 걸음 (걸음마다 dt_mpc, 거리 = 기준 속도 x dt_mpc) 동안 정확히 이산화 (닫힌 꼴) 하고, 걸음마다 경로 곡률과 속도가
  달라서 시변 (LTV) 입니다. 비용 = 거리 가중 (옆 · 방향 오차², 정상 상태 입력과의 차², 곡률 변화율²) + 끝 비용 (리카티 해),
  제약 = 곡률 한계 (조향 한계) · 걸음당 곡률 변화 (조향 속도 한계). QP 는 qp.solve_qp (ADMM) 로 매 주기 풉니다.
  d_e (옆 미끄럼: 기운 바닥), d_psi (곡률 치우침: 짐 쏠림 · 바퀴 지름 차), d_c (조향 치우침) 는 칼만 필터로 추정하고
  (진행 방향마다 따로 기억), 정상 상태 목표 (e 0, psi -d_e, u_ss = kappa - d_psi - d_c) 를 비용에 넣어 일정한 외란이 있어도
  옆 오차가 0 으로 갑니다 (offset-free: 잰 값 3 개 = 외란 3 개라 정상 상태가 늘 풀림).

도킹 (_dock 이 붙은 이름: stanley_dock · lqi_dock · mpc_dock)
  구간 끝 zone_m 안에서 경로가 끝 자세의 직선 가까이 (line_tol_m · line_heading_rad) 있는 부분에 들어오면 경로 대신 끝 자세로 바로 가는 극좌표 자세 제어
  (Aicardi et al. 1995, Astolfi 1999 의 꼴) 로 바꿉니다. rho = 끝까지 거리, alpha = 끝을 보는 방향 - 진행 방향,
  beta = 끝 자세 방향 - 끝을 보는 방향, kappa = (k_alpha alpha + k_beta beta) / max(rho, rho_min).
  호 길이 대신 tau = -ln(rho) 로 보면 [alpha, beta] 가 선형 시불변이라 k_alpha > 1, k_beta < 0 이면 수렴하고, 이득이
  1/rho 로 커져서 끝에 다가갈수록 일정한 외란의 영향이 줄어듭니다 (k_alpha 5, k_beta -4 면 오차가 rho² 로 줄어듦).
  자세 제어에는 적분이 없으므로, 들어오는 순간 기준 제어기가 외란을 메우던 곡률 (disturbance_curvature) 을 이어받아 더하고,
  옆 미끄럼 각 추정 (crab_angle, MPC 만) 이 있으면 차체 방향 대신 실제로 움직이는 방향으로 alpha 를 셉니다.

ILC (ilc.py)
  같은 경로를 되풀이할 때 앞 주행의 옆 오차로 경로 표본별 조향 앞먹임 ff 를 고칩니다. ff 는 PathTracker.ff 로 어느 제어기에나
  더해집니다 (진행 방향 기준).
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Optional, Tuple

import numpy as np

from forklift_b.path_tracking.path_gen import FORWARD, REVERSE, Trajectory
from forklift_b.path_tracking.qp import solve_qp
from forklift_b.path_tracking.vehicle_model import ForkliftGeometry, VehicleState, wrap_pi

TRACK, STOP, ALIGN, DONE = "TRACK", "STOP", "ALIGN", "DONE"


@dataclass
class TrackerCommand:
    v_cmd: float            # 포크 쪽 + (m/s)
    steer_cmd: float        # 조향 관절 목표 (rad, 한계 · 속도 제한 적용)
    steer_raw: float        # 제어기가 낸 그대로 (rad)
    phase: str
    segment: int
    done: bool
    ctrl_xy: Tuple[float, float]      # 제어기 기준점 (PP · LQI: P, Stanley: C)
    target_xy: Tuple[float, float]    # PP: 앞보기 점, Stanley: C 의 경로 위 가장 가까운 점, LQI: P 의 경로 위 가장 가까운 점
    ctrl_cte: float                   # 기준점의 옆 오차 (m, 왼쪽 +)
    ctrl_heading_err: float           # 경로 진행 방향 - 지게차 진행 방향 (rad)


class PathTracker:
    name = "base"
    END_WINDOW_M = 0.6      # 남은 호 길이가 이 안일 때만 구간 끝 도달을 봄

    def __init__(self, traj: Trajectory, geom: ForkliftGeometry, *, v_min: float = 0.08, goal_tol_m: float = 0.05,
                 stop_speed_mps: float = 0.03, align_tol_rad: float = 0.05, align_timeout_s: float = 3.0):
        self.traj = traj
        self.geom = geom
        self.v_min = float(v_min)
        self.goal_tol = float(goal_tol_m)
        self.stop_speed = float(stop_speed_mps)
        self.align_tol = float(align_tol_rad)
        self.align_timeout = float(align_timeout_s)
        self.cos_t = np.cos(traj.travel_yaw)
        self.sin_t = np.sin(traj.travel_yaw)
        # ILC 등이 넣는 경로 표본별 조향 앞먹임 (진행 방향 기준 rad, 길이 traj.n). None 이면 쓰지 않음
        self.ff: Optional[np.ndarray] = None
        self.reset()

    # ---- 경로 위 위치 ----
    def reset(self) -> None:
        self.seg = 0
        self.phase = TRACK
        lo, _ = self.traj.segment_ranges[0]
        self.idx = lo
        self.ctrl_idx = lo
        self.prev_cmd: Optional[float] = None
        self.done = False
        self._align_t = 0.0
        self._dt = 0.0

    def _nearest(self, px: float, py: float, hint: int, lo: int, hi: int, back: int = 20, fwd: int = 100) -> int:
        a = max(lo, hint - back)
        b = min(hi, hint + fwd)
        dx = self.traj.x[a:b + 1] - px
        dy = self.traj.y[a:b + 1] - py
        return a + int(np.argmin(dx * dx + dy * dy))

    def _lateral(self, px: float, py: float, i: int) -> Tuple[float, float]:
        """표본 i 의 진행 접선 기준 (옆 오차 왼쪽 +, 앞뒤 오프셋)."""
        dx = px - self.traj.x[i]
        dy = py - self.traj.y[i]
        c, s = self.cos_t[i], self.sin_t[i]
        return (-dx * s + dy * c, dx * c + dy * s)

    def _seg(self) -> Tuple[int, int, int]:
        lo, hi = self.traj.segment_ranges[self.seg]
        return lo, hi, int(self.traj.direction[lo])

    # ---- 제어기마다 다른 부분 ----
    def _steer(self, st: VehicleState, lo: int, hi: int, d: int):
        raise NotImplementedError

    # ILC 앞먹임 (ilc.py) 을 조향 명령에 그대로 더할지. MPC 는 대신 예측 모델에 넣음 (MpcTracker 참고)
    ff_as_input = True

    def disturbance_curvature(self, d: int) -> float:
        """지금 일정한 외란을 메우려고 더하고 있는 진행 곡률 (1/m). 적분 · 외란 추정이 없는 제어기는 0. 도킹이 이어받음."""
        return 0.0

    def crab_angle(self, d: int) -> float:
        """추정한 옆 미끄럼 각 (실제 움직이는 방향 - 차체 진행 방향, rad). 추정이 없는 제어기는 0. 도킹이 이어받음."""
        return 0.0

    # ---- 한 주기 ----
    def _limit(self, raw: float, st: VehicleState, dt: float) -> float:
        lim = self.geom.steer_limit_rad
        target = max(-lim, min(lim, raw))
        prev = st.steer if self.prev_cmd is None else self.prev_cmd
        step = self.geom.steer_rate_rad_s * dt
        cmd = prev + max(-step, min(step, target - prev))
        self.prev_cmd = cmd
        return cmd

    def step(self, st: VehicleState, dt: float) -> TrackerCommand:
        self._dt = float(dt)
        lo, hi, d = self._seg()
        self.idx = self._nearest(st.x, st.y, self.idx, lo, hi)
        hold = st.steer if self.prev_cmd is None else self.prev_cmd

        if self.phase == TRACK:
            # 구간 끝 근처까지 왔고 (닫힌 경로 · 되돌아오는 경로에서 출발하자마자 서지 않게), 끝 접선 기준으로 끝에 닿았으면 정지
            near_end = float(self.traj.s[hi] - self.traj.s[self.idx]) <= self.END_WINDOW_M
            end_along = (st.x - self.traj.x[hi]) * self.cos_t[hi] + (st.y - self.traj.y[hi]) * self.sin_t[hi]
            if near_end and end_along >= -self.goal_tol:
                self.phase = STOP

        if self.phase == STOP and abs(st.v) < self.stop_speed:
            if self.seg >= len(self.traj.segment_ranges) - 1:
                self.phase = DONE
                self.done = True
            else:
                self.seg += 1
                lo, hi, d = self._seg()
                self.idx = self.ctrl_idx = lo
                self.idx = self._nearest(st.x, st.y, self.idx, lo, hi)
                self.phase = ALIGN
                self._align_t = 0.0

        if self.phase in (STOP, DONE):
            e, _ = self._lateral(st.x, st.y, self.idx)
            return TrackerCommand(0.0, self._limit(hold, st, dt), hold, self.phase, self.seg, self.done,
                                  (st.x, st.y), (float(self.traj.x[self.idx]), float(self.traj.y[self.idx])), e,
                                  wrap_pi(float(self.traj.travel_yaw[self.idx]) - (st.heading if d == FORWARD else st.heading + math.pi)))

        raw, ctrl_xy, target_xy, e, psi_e = self._steer(st, lo, hi, d)
        if self.ff is not None and self.phase == TRACK and self.ff_as_input:
            raw += d * float(self.ff[self.idx])
        cmd = self._limit(raw, st, dt)
        if self.phase == ALIGN:
            self._align_t += dt
            lim = self.geom.steer_limit_rad
            settled = abs(cmd - max(-lim, min(lim, raw))) < self.align_tol and abs(st.steer - cmd) < self.align_tol
            if settled or self._align_t >= self.align_timeout:
                self.phase = TRACK
            v_cmd = 0.0
        else:
            v_cmd = d * max(self.v_min, float(self.traj.v_ref[self.idx]))
        return TrackerCommand(v_cmd, cmd, raw, self.phase, self.seg, False, ctrl_xy, target_xy, e, psi_e)


class PurePursuitTracker(PathTracker):
    name = "pure_pursuit"

    def __init__(self, traj, geom, *, lookahead_min_m: float = 1.2, lookahead_gain_s: float = 0.8,
                 lookahead_max_m: float = 3.5, **kw):
        self.ld_min = float(lookahead_min_m)
        self.ld_gain = float(lookahead_gain_s)
        self.ld_max = float(lookahead_max_m)
        super().__init__(traj, geom, **kw)

    def lookahead(self, v: float) -> float:
        return max(self.ld_min, min(self.ld_max, self.ld_min + self.ld_gain * abs(v)))

    def _target(self, lo: int, hi: int, ld: float) -> Tuple[float, float]:
        t = self.traj
        s_t = float(t.s[self.idx]) + ld
        if s_t >= float(t.s[hi]):
            over = s_t - float(t.s[hi])
            return (float(t.x[hi] + over * self.cos_t[hi]), float(t.y[hi] + over * self.sin_t[hi]))
        j = lo + int(np.searchsorted(t.s[lo:hi + 1], s_t))
        j = max(lo + 1, min(hi, j))
        f = (s_t - float(t.s[j - 1])) / max(1e-9, float(t.s[j] - t.s[j - 1]))
        return (float(t.x[j - 1] + f * (t.x[j] - t.x[j - 1])), float(t.y[j - 1] + f * (t.y[j] - t.y[j - 1])))

    def _steer(self, st, lo, hi, d):
        travel = st.heading if d == FORWARD else st.heading + math.pi
        tx, ty = self._target(lo, hi, self.lookahead(st.v))
        dx, dy = tx - st.x, ty - st.y
        dist = max(1e-3, math.hypot(dx, dy))
        alpha = wrap_pi(math.atan2(dy, dx) - travel)
        kappa = 2.0 * math.sin(alpha) / dist
        raw = d * math.atan(self.geom.wheelbase_m * kappa)
        e, _ = self._lateral(st.x, st.y, self.idx)
        psi_e = wrap_pi(float(self.traj.travel_yaw[self.idx]) - travel)
        return raw, (st.x, st.y), (tx, ty), e, psi_e


class StanleyTracker(PathTracker):
    """기준점 C 가 따라갈 곡선은 P 의 기준 경로가 아니라 "P 가 경로 위, 방향이 기준 방향일 때 C 가 지나는 곡선"
    (전진 P + L h_ref, 후진 P - L h_ref) 입니다. 이 곡선의 접선 방향이 곧 그 자리에서 필요한 조향을 담고 있어
    (원 위에서 접선 = h + atan(L kappa)) 곡선 구간에서도 P 가 안쪽으로 파고들지 않습니다."""

    name = "stanley"

    def __init__(self, traj, geom, *, k_cte: float = 1.2, k_heading: float = 1.0, k_soft_mps: float = 0.4,
                 k_i_cte: float = 0.0, i_cte_limit_rad: float = 0.10, **kw):
        self.k = float(k_cte)
        self.k_h = float(k_heading)
        self.k_soft = float(k_soft_mps)
        self.k_i = float(k_i_cte)                 # 옆 오차 적분 (rad / (m s)), 0 이면 원래 Stanley
        self.i_limit = float(i_cte_limit_rad)
        self._e_int = 0.0
        self._e_seg = -1
        L = geom.wheelbase_m
        sgn = traj.direction.astype(float)
        self.cx = traj.x + sgn * L * np.cos(traj.heading)
        self.cy = traj.y + sgn * L * np.sin(traj.heading)
        cyaw = np.zeros(traj.n)
        ckappa = np.zeros(traj.n)
        for lo, hi in traj.segment_ranges:
            gx = np.gradient(self.cx[lo:hi + 1])
            gy = np.gradient(self.cy[lo:hi + 1])
            yaw = np.unwrap(np.arctan2(gy, gx))
            ds = np.maximum(np.hypot(gx, gy), 1e-9)
            cyaw[lo:hi + 1] = yaw
            ckappa[lo:hi + 1] = np.gradient(yaw) / ds
        self.cyaw = cyaw
        self.ckappa = ckappa          # C 곡선의 곡률 (표본 사이 접선 보간용)
        self.c_cos, self.c_sin = np.cos(cyaw), np.sin(cyaw)
        super().__init__(traj, geom, **kw)

    def control_point(self, st: VehicleState, d: int) -> Tuple[float, float]:
        L = self.geom.wheelbase_m
        sgn = 1.0 if d == FORWARD else -1.0
        return (st.x + sgn * L * math.cos(st.heading), st.y + sgn * L * math.sin(st.heading))

    def _nearest_c(self, px: float, py: float, hint: int, lo: int, hi: int, back: int = 20, fwd: int = 100) -> int:
        a = max(lo, hint - back)
        b = min(hi, hint + fwd)
        dx = self.cx[a:b + 1] - px
        dy = self.cy[a:b + 1] - py
        return a + int(np.argmin(dx * dx + dy * dy))

    def _steer(self, st, lo, hi, d):
        cx, cy = self.control_point(st, d)
        self.ctrl_idx = self._nearest_c(cx, cy, max(self.ctrl_idx, self.idx - 20), lo, hi)
        i = self.ctrl_idx
        dx, dy = cx - self.cx[i], cy - self.cy[i]
        e = -dx * self.c_sin[i] + dy * self.c_cos[i]          # C 곡선 진행 방향의 왼쪽 +
        along = dx * self.c_cos[i] + dy * self.c_sin[i]
        if i < hi:                                             # 끝을 넘으면 끝 접선 그대로
            along_k = along
        else:
            along_k = min(0.0, along)
        travel = st.heading if d == FORWARD else st.heading + math.pi
        psi_e = wrap_pi(float(self.cyaw[i]) + float(self.ckappa[i]) * along_k - travel)
        delta_travel = self.k_h * psi_e - math.atan2(self.k * e, self.k_soft + abs(st.v))
        if self.k_i > 0.0:
            # 옆 오차 적분 (미끄럼 · 조향 치우침 같은 정상 상태 오차 제거). 구간이 바뀌거나 멈춰 맞출 때는 비움
            if self._e_seg != self.seg or self.phase != TRACK:
                self._e_int, self._e_seg = 0.0, self.seg
            else:
                self._e_int += e * self._dt
            i_term = max(-self.i_limit, min(self.i_limit, self.k_i * self._e_int))
            self._e_int = i_term / self.k_i
            delta_travel -= i_term
        raw = d * delta_travel
        return raw, (cx, cy), (float(self.cx[i]), float(self.cy[i])), e, psi_e

    def disturbance_curvature(self, d: int) -> float:
        if self.k_i <= 0.0:
            return 0.0
        return math.tan(-self.k_i * self._e_int) / self.geom.wheelbase_m


def _expm(m: np.ndarray) -> np.ndarray:
    """작은 정사각 행렬의 지수 (스케일링 · 제곱 + 테일러 18 항, numpy 만)."""
    m = np.asarray(m, float)
    norm = float(np.abs(m).sum(axis=1).max()) if m.size else 0.0
    k = max(0, int(math.ceil(math.log2(norm))) + 1) if norm > 0.5 else 0
    a = m / (2.0 ** k)
    out = np.eye(m.shape[0])
    term = np.eye(m.shape[0])
    for i in range(1, 19):
        term = term @ a / i
        out = out + term
    for _ in range(k):
        out = out @ out
    return out


def discretize(a: np.ndarray, b: np.ndarray, step: float) -> Tuple[np.ndarray, np.ndarray]:
    """연속 모델 (a, b) 의 영차 유지 이산화."""
    n, m = a.shape[0], b.shape[1]
    big = np.zeros((n + m, n + m))
    big[:n, :n] = a
    big[:n, n:] = b
    e = _expm(big * step)
    return e[:n, :n], e[:n, n:]


def dlqr(a: np.ndarray, b: np.ndarray, q: np.ndarray, r: np.ndarray, *, iters: int = 80,
         tol: float = 1e-11) -> Tuple[np.ndarray, np.ndarray]:
    """이산 LQR: u = -K x 의 K 와 리카티 해 P. 구조 보존 배가법 (SDA) 으로 풀고 (numpy 만),
    수렴하지 않으면 리카티 반복으로 마저 풉니다."""
    n = a.shape[0]
    eye = np.eye(n)
    ak, gk, hk = a.copy(), b @ np.linalg.solve(r, b.T), q.copy()
    for _ in range(iters):
        w = np.linalg.inv(eye + gk @ hk)
        a_next = ak @ w @ ak
        g_next = gk + ak @ w @ gk @ ak.T
        h_next = hk + ak.T @ hk @ w @ ak
        delta = float(np.linalg.norm(h_next - hk))
        ak, gk, hk = a_next, 0.5 * (g_next + g_next.T), 0.5 * (h_next + h_next.T)
        if delta <= tol * max(1.0, float(np.linalg.norm(hk))):
            break
    p = hk
    for _ in range(20000):                       # 다듬기 (SDA 가 이미 수렴했으면 한두 번에 끝남)
        k = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
        p_next = q + a.T @ p @ (a - b @ k)
        p_next = 0.5 * (p_next + p_next.T)
        if float(np.linalg.norm(p_next - p)) <= 1e-12 * max(1.0, float(np.linalg.norm(p_next))):
            p = p_next
            break
        p = p_next
    k = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
    return k, p


def lqi_model(u: float, dt: float, tau: float) -> Tuple[np.ndarray, np.ndarray]:
    """호 길이 기준 오차 모델 [z, e, psi, w] 를 한 주기 (ds = u dt) 로 이산화한 (A, B)."""
    lag = max(1e-4, u * tau)                     # 조향 지연을 거리로
    a = np.zeros((4, 4))
    a[0, 1] = a[1, 2] = a[2, 3] = 1.0
    a[3, 3] = -1.0 / lag
    b = np.zeros((4, 1))
    b[3, 0] = 1.0 / lag
    return discretize(a, b, u * dt)


def lqi_gain(u: float, dt: float, tau: float, q_diag, r: float) -> np.ndarray:
    """속도 u 에서의 이득 K (길이 4: z, e, psi, w)."""
    a, b = lqi_model(u, dt, tau)
    k, _ = dlqr(a, b, np.diag(np.asarray(q_diag, float)), np.array([[float(r)]]))
    return k[0]


class LqiTracker(PathTracker):
    """LQR + 곡률 앞먹임 + 옆 오차 적분 (LQI). 기준점은 고정 축 가운데 P (모듈 설명 참고).

    가중치는 Bryson 규칙 (항목마다 1 / 허용 크기²) 으로 정합니다. 단위는 호 길이 기준입니다.
      max_int_m2: 옆 오차 거리 적분 z (m · m),  max_cte_m: e (m),  max_heading_rad: psi (rad),
      max_curv_err: w (1/m),  max_curv_cmd: w_cmd (1/m, 입력)
    기본값 (0.15, 0.10, 0.15, 1.0, 0.20) 에서 60 Hz, 조향 지연 0.08 s 일 때 K ≈ [1.3, 3.5, 3.0~3.2, 0.05~0.24] (속도 0.15 ~ 1.0 m/s),
    닫힌 고리 극점은 호 길이 기준 -0.73, -1.09 ± 0.78j (1/m) 로 속도와 거의 무관합니다 (감쇠비 약 0.8, 적분이 1.4 m 에 63 %).
    옆 오차 5 cm 에 조향 약 0.24 rad 를 냅니다.
    """

    name = "lqi"

    def __init__(self, traj, geom, *, max_int_m2: float = 0.15, max_cte_m: float = 0.10, max_heading_rad: float = 0.15,
                 max_curv_err: float = 1.0, max_curv_cmd: float = 0.20, steer_tau_s: float = 0.08,
                 speed_floor_mps: float = 0.15, speed_step_mps: float = 0.05, ff_preview_s: float = 0.10,
                 i_limit_curv: float = 0.15, **kw):
        self.q_diag = [1.0 / max_int_m2 ** 2, 1.0 / max_cte_m ** 2, 1.0 / max_heading_rad ** 2, 1.0 / max_curv_err ** 2]
        self.r = 1.0 / max_curv_cmd ** 2
        self.tau = float(steer_tau_s)
        self.speed_floor = float(speed_floor_mps)
        self.speed_step = float(speed_step_mps)
        self.ff_preview = float(ff_preview_s)
        self.i_limit = float(i_limit_curv)       # 적분항이 낼 수 있는 곡률 (1/m), 0.15 면 조향 약 0.21 rad
        self._tables: Dict[float, Tuple[np.ndarray, np.ndarray]] = {}
        self._z = 0.0
        self._z_seg = -1
        self.last_terms: Dict[str, float] = {}
        super().__init__(traj, geom, **kw)

    def reset(self) -> None:
        super().reset()
        self._z = 0.0
        self._z_seg = -1

    def gain_table(self, dt: float) -> Tuple[np.ndarray, np.ndarray]:
        key = round(float(dt), 9)
        if key not in self._tables:
            top = max(self.speed_floor, float(np.max(self.traj.v_ref)) if self.traj.n else 1.0) + self.speed_step
            speeds = np.arange(self.speed_floor, top + 1e-9, self.speed_step)
            gains = np.array([lqi_gain(u, dt, self.tau, self.q_diag, self.r) for u in speeds])
            self._tables[key] = (speeds, gains)
        return self._tables[key]

    def gain(self, u: float, dt: float) -> np.ndarray:
        speeds, gains = self.gain_table(dt)
        u = min(max(float(u), float(speeds[0])), float(speeds[-1]))
        return np.array([np.interp(u, speeds, gains[:, j]) for j in range(gains.shape[1])])

    def _kappa_at(self, s_query: float, lo: int, hi: int) -> float:
        t = self.traj
        if s_query >= float(t.s[hi]):
            return float(t.kappa[hi])
        return float(np.interp(s_query, t.s[lo:hi + 1], t.kappa[lo:hi + 1]))

    def _steer(self, st, lo, hi, d):
        L = self.geom.wheelbase_m
        dt = self._dt if self._dt > 0 else 1.0 / 60.0
        i = self.idx
        e, along = self._lateral(st.x, st.y, i)
        kappa = float(self.traj.kappa[i])
        along_k = along if i < hi else min(0.0, along)
        travel = st.heading if d == FORWARD else st.heading + math.pi
        psi = wrap_pi(travel - (float(self.traj.travel_yaw[i]) + kappa * along_k))
        w = math.tan(d * st.steer) / L - kappa
        u_meas = abs(st.v)
        k = self.gain(max(self.speed_floor, u_meas), dt)
        if self._z_seg != self.seg or self.phase != TRACK:
            self._z, self._z_seg = 0.0, self.seg     # 구간이 바뀌거나 멈춰 맞출 때는 적분을 비움
        if abs(k[0]) > 1e-12:
            zmax = self.i_limit / abs(k[0])
            self._z = max(-zmax, min(zmax, self._z))
        w_cmd = -float(k[0] * self._z + k[1] * e + k[2] * psi + k[3] * w)
        kappa_ff = self._kappa_at(float(self.traj.s[i]) + along_k + u_meas * self.ff_preview, lo, hi)
        delta_travel = math.atan(L * (kappa_ff + w_cmd))
        lim = self.geom.steer_limit_rad
        if self.phase == TRACK and abs(delta_travel) < lim:
            self._z += e * u_meas * dt               # 거리 적분 (조향이 포화되면 쌓지 않음)
        self.last_terms = dict(kappa_ff=kappa_ff, w_cmd=w_cmd, z_term=-float(k[0] * self._z), e=e, psi=psi, w=w)
        raw = d * delta_travel
        return raw, (st.x, st.y), (float(self.traj.x[i]), float(self.traj.y[i])), e, -psi

    def disturbance_curvature(self, d: int) -> float:
        return float(self.last_terms.get("z_term", 0.0)) if self._z_seg == self.seg else 0.0


def _chain_discrete(h: np.ndarray, lam: np.ndarray, decay: float):
    """[e, psi, c] 사슬의 정확한 이산화 (걸음 거리 h, 조향 지연 거리 lam = |v| tau, E = exp(-dt/tau)).
    돌려줌: Ad (k, 3, 3), Bd (k, 3) [u + d_c 에 곱함], Gd (k, 3) [d_psi - kappa 에 곱함]."""
    h = np.asarray(h, float)
    lam = np.asarray(lam, float)
    E = float(decay)
    phi1 = (1.0 - E) * lam
    k = h.size
    Ad = np.zeros((k, 3, 3))
    Ad[:, 0, 0] = Ad[:, 1, 1] = 1.0
    Ad[:, 0, 1] = h
    Ad[:, 0, 2] = (h - phi1) * lam
    Ad[:, 1, 2] = phi1
    Ad[:, 2, 2] = E
    Bd = np.stack([0.5 * h * h - (h - phi1) * lam, h - phi1, np.full(k, 1.0 - E)], axis=1)
    Gd = np.stack([0.5 * h * h, h, np.zeros(k)], axis=1)
    return Ad, Bd, Gd


class MpcTracker(PathTracker):
    """외란 추정을 넣은 offset-free LTV-MPC (모듈 설명 참고). 가중치는 LQI 와 같은 Bryson 규칙 (호 길이 기준)."""

    name = "mpc"

    def __init__(self, traj, geom, *, horizon_steps: float = 25, step_s: float = 0.08, max_cte_m: float = 0.03,
                 max_heading_rad: float = 0.15, max_curv_dev: float = 0.20, max_curv_rate_per_m: float = 1.0,
                 steer_tau_s: float = 0.08, speed_floor_mps: float = 0.15, kf_meas_cte_m: float = 0.01,
                 kf_meas_heading_rad: float = 0.005, kf_meas_curv: float = 0.01, kf_proc_curv: float = 0.05,
                 kf_proc_dist: float = 0.02, disturbance_limit: float = 0.3, use_disturbance: float = 1.0, **kw):
        self.N = max(2, int(horizon_steps))
        self.dt_mpc = float(step_s)
        self.q = np.array([1.0 / max_cte_m ** 2, 1.0 / max_heading_rad ** 2, 0.0])
        self.r = 1.0 / max_curv_dev ** 2
        self.r_rate = 1.0 / max_curv_rate_per_m ** 2
        self.tau = float(steer_tau_s)
        self.v_floor = float(speed_floor_mps)
        self.kf_R = np.diag([kf_meas_cte_m ** 2, kf_meas_heading_rad ** 2, kf_meas_curv ** 2])
        self.kf_q = np.array([1e-6, 1e-6, kf_proc_curv ** 2, kf_proc_dist ** 2, kf_proc_dist ** 2, kf_proc_dist ** 2])
        self.d_limit = float(disturbance_limit)
        self.use_d = bool(use_disturbance)
        # 외란 [d_e (옆 미끄럼: de/ds 에 더해짐), d_psi (곡률 치우침), d_c (조향 치우침)], 진행 방향마다 따로
        self._d = {FORWARD: np.zeros(3), REVERSE: np.zeros(3)}
        self._dP = {FORWARD: np.eye(3) * 0.05 ** 2, REVERSE: np.eye(3) * 0.05 ** 2}
        self._term_cache: Dict[Tuple[float, float], np.ndarray] = {}
        self.last_terms: Dict[str, float] = {}
        super().__init__(traj, geom, **kw)
        D = np.eye(self.N) - np.eye(self.N, k=-1)
        self._A = np.vstack([np.eye(self.N), D])
        self._D = D

    def reset(self) -> None:
        super().reset()
        self._kf_x: Optional[np.ndarray] = None
        self._kf_P: Optional[np.ndarray] = None
        self._kf_seg = -1
        self._U: Optional[np.ndarray] = None
        self._Y: Optional[np.ndarray] = None
        self.qp_iters = 0
        self.qp_status = ""

    @property
    def disturbance(self) -> Dict[int, np.ndarray]:
        return {k: v.copy() for k, v in self._d.items()}

    def disturbance_curvature(self, d: int) -> float:
        if not self.use_d:
            return 0.0
        _, dpsi, dc = self._d[d]
        return -float(dpsi + dc)

    def crab_angle(self, d: int) -> float:
        return math.atan(float(self._d[d][0])) if self.use_d else 0.0

    # ILC 앞먹임을 명령에 더하면, 다음 걸음의 변화율 제약 기준 (직전 명령) 과 칼만 필터가 그것을 MPC 자신의 출력으로 여겨
    # 앞먹임을 되돌리거나 쌓습니다 (Isaac 에서 발산). 그래서 MPC 는 앞먹임을 "그 자리에서 더 필요했던 곡률" 로 읽어
    # 방향 변화 모델에 넣습니다: dpsi/ds = c - kappa + d_psi - ff_c(s). QP 와 칼만 필터가 같은 항을 알고 있으므로 서로 지우지 않음.
    ff_as_input = False

    def _ff_curv(self, s_query: np.ndarray, lo: int, hi: int) -> np.ndarray:
        if self.ff is None:
            return np.zeros_like(s_query)
        return np.tan(self._seg_interp(self.ff, s_query, lo, hi)) / self.geom.wheelbase_m

    def _seg_interp(self, arr: np.ndarray, s_q: np.ndarray, lo: int, hi: int) -> np.ndarray:
        s = self.traj.s[lo:hi + 1]
        return np.interp(s_q, s, arr[lo:hi + 1], left=float(arr[lo]), right=float(arr[hi]))

    def _terminal(self, h: float, lam: float) -> np.ndarray:
        key = (round(h, 4), round(lam, 4))
        P = self._term_cache.get(key)
        if P is None:
            Ad, Bd, _ = _chain_discrete(np.array([h]), np.array([lam]), math.exp(-self.dt_mpc / self.tau))
            _, P = dlqr(Ad[0], Bd[0][:, None], np.diag(self.q) * h + np.diag([0.0, 0.0, 1e-6]), np.array([[self.r * h]]))
            self._term_cache[key] = P
        return P

    def _kf(self, e: float, psi: float, c: float, kappa: float, u_abs: float, dt: float, d: int) -> np.ndarray:
        """칼만 필터 [e, psi, c, d_e, d_psi, d_c]. 추정한 [e, psi, c] 를 돌려주고 외란 추정은 self._d[d] 에 둠."""
        meas = np.array([e, psi, c])
        if self._kf_x is None or self._kf_seg != self.seg or self.phase != TRACK:
            self._kf_x = np.concatenate([meas, self._d[d]])
            P = np.zeros((6, 6))
            P[:3, :3] = self.kf_R
            P[3:, 3:] = self._dP[d]
            self._kf_P = P
            self._kf_seg = self.seg
            return meas
        if u_abs < 0.05:
            self._kf_x[:3] = meas
            return meas
        L = self.geom.wheelbase_m
        h = u_abs * dt
        lam = u_abs * self.tau
        Ad, Bd, Gd = _chain_discrete(np.array([h]), np.array([lam]), math.exp(-dt / self.tau))
        F = np.eye(6)
        F[:3, :3] = Ad[0]
        F[0, 3] = h
        F[:3, 4] = Gd[0]
        F[:3, 5] = Bd[0]
        u_prev = math.tan(d * (self.prev_cmd if self.prev_cmd is not None else 0.0)) / L
        x = F @ self._kf_x
        x[:3] += Bd[0] * u_prev - Gd[0] * kappa
        P = F @ self._kf_P @ F.T + np.diag(self.kf_q * h)
        S = P[:3, :3] + self.kf_R
        K = np.linalg.solve(S, P[:3, :]).T
        x = x + K @ (meas - x[:3])
        P = P - K @ P[:3, :]
        x[3:] = np.clip(x[3:], -self.d_limit, self.d_limit)
        self._kf_x, self._kf_P = x, 0.5 * (P + P.T)
        self._d[d] = x[3:].copy()
        self._dP[d] = self._kf_P[3:, 3:].copy()
        return x[:3].copy()

    def _steer(self, st, lo, hi, d):
        L = self.geom.wheelbase_m
        dt = self._dt if self._dt > 0 else 1.0 / 60.0
        t = self.traj
        i = self.idx
        e, along = self._lateral(st.x, st.y, i)
        along_k = along if i < hi else min(0.0, along)
        travel = st.heading if d == FORWARD else st.heading + math.pi
        psi = wrap_pi(travel - (float(t.travel_yaw[i]) + float(t.kappa[i]) * along_k))
        c_meas = math.tan(d * st.steer) / L
        s0 = float(t.s[i]) + along_k
        u_abs = abs(st.v)
        x0 = self._kf(e, psi, c_meas, float(t.kappa[i]) + float(self._ff_curv(np.array([s0]), lo, hi)[0]), u_abs, dt, d)
        de, dpsi, dc = (self._d[d] if self.use_d else np.zeros(3))
        # ---- 앞 N 걸음: 기준 속도로 나아가며 곡률을 읽음 ----
        N, Dt = self.N, self.dt_mpc
        s_k = np.empty(N)
        v_k = np.empty(N)
        s_cur = s0
        for k in range(N):
            v = max(self.v_floor, float(self._seg_interp(t.v_ref, np.array([s_cur]), lo, hi)[0]), u_abs if k == 0 else 0.0)
            v_k[k] = v
            s_k[k] = s_cur
            s_cur += v * Dt
        h = v_k * Dt
        lam = v_k * self.tau
        kap = self._seg_interp(t.kappa, s_k + 0.5 * h, lo, hi) + self._ff_curv(s_k + 0.5 * h, lo, hi)
        Ad, Bd, Gd = _chain_discrete(h, lam, math.exp(-Dt / self.tau))
        g = Bd * dc + Gd * (dpsi - kap)[:, None]
        g[:, 0] += h * de
        # ---- 응축: X_{k+1} = free_{k+1} + Su_{k+1} U ----
        free = np.zeros((N + 1, 3))
        free[0] = x0
        Su = np.zeros((N + 1, 3, N))
        for k in range(N):
            free[k + 1] = Ad[k] @ free[k] + g[k]
            Su[k + 1] = Ad[k] @ Su[k]
            Su[k + 1, :, k] += Bd[k]
        # 정상 상태: e = 0, psi = -d_e (옆 미끄럼만큼 비스듬히), c = kappa - d_psi, u = kappa - d_psi - d_c
        u_ss = kap - dpsi - dc
        H = np.zeros((N, N))
        f = np.zeros(N)
        for k in range(1, N):
            Qk = self.q * h[k - 1]
            x_ref = np.array([0.0, -de, kap[k - 1] - dpsi])
            H += Su[k].T @ (Qk[:, None] * Su[k])
            f += Su[k].T @ (Qk * (free[k] - x_ref))
        P = self._terminal(float(h[-1]), float(lam[-1]))
        x_ref_N = np.array([0.0, -de, kap[-1] - dpsi])
        H += Su[N].T @ P @ Su[N]
        f += Su[N].T @ P @ (free[N] - x_ref_N)
        Rk = self.r * h
        H[np.diag_indices(N)] += Rk
        f -= Rk * u_ss
        u_prev = math.tan(d * (self.prev_cmd if self.prev_cmd is not None else st.steer)) / L
        b0 = np.zeros(N)
        b0[0] = u_prev
        Wr = self.r_rate / np.maximum(h, 1e-4)
        H += self._D.T @ (Wr[:, None] * self._D)
        f -= self._D.T @ (Wr * b0)
        cmax = math.tan(0.98 * self.geom.steer_limit_rad) / L
        dmax = self.geom.steer_rate_rad_s * Dt / L
        lo_c = np.concatenate([np.full(N, -cmax), b0 - dmax])
        hi_c = np.concatenate([np.full(N, cmax), b0 + dmax])
        warm = None if self._U is None else np.concatenate([self._U[1:], self._U[-1:]])
        res = solve_qp(H, f, self._A, lo_c, hi_c, x0=warm, y0=self._Y)
        U = np.clip(res.x, -cmax, cmax)
        self._U, self._Y = U, (res.y if res.status != "unconstrained" else None)
        self.qp_iters, self.qp_status = res.iters, res.status
        delta_travel = math.atan(L * float(U[0]))
        self.last_terms = dict(u0=float(U[0]), kappa=float(kap[0]), d_e=float(de), d_psi=float(dpsi), d_c=float(dc), e=e, psi=psi)
        raw = d * delta_travel
        return raw, (st.x, st.y), (float(t.x[i]), float(t.y[i])), e, -psi


class PostureDockMixin:
    """구간 끝의 곧은 부분에서 극좌표 자세 제어로 끝 자세를 맞춤 (모듈 설명 참고). 다른 제어기 앞에 섞어 씀."""

    def __init__(self, traj, geom, *, dock_zone_m: float = 2.0, dock_k_alpha: float = 5.0, dock_k_beta: float = -4.0,
                 dock_rho_min_m: float = 0.25, dock_line_tol_m: float = 0.02, dock_line_heading_rad: float = 0.10,
                 dock_min_zone_m: float = 0.5, dock_all_segments: float = 1.0, **kw):
        self.dock_k_alpha = float(dock_k_alpha)
        self.dock_k_beta = float(dock_k_beta)
        self.dock_rho_min = float(dock_rho_min_m)
        starts = []
        last = len(traj.segment_ranges) - 1
        for k, (lo, hi) in enumerate(traj.segment_ranges):
            if not bool(dock_all_segments) and k != last:
                starts.append(None)
                continue
            # 끝에서 뒤로 가며, 경로가 끝 자세의 직선 (끝을 지나 끝 방향으로 그은 선) 에서 line_tol_m 안 · 방향 차 line_heading_rad 안인
            # 곳까지 (zone_m 이하) 를 도킹 구역으로. 곡선 위에서 자세 제어가 곡선을 가로지르지 않게
            xg, yg, thg = float(traj.x[hi]), float(traj.y[hi]), float(traj.travel_yaw[hi])
            px, py = traj.x[lo:hi + 1] - xg, traj.y[lo:hi + 1] - yg
            off = -px * math.sin(thg) + py * math.cos(thg)
            dyaw = np.abs(np.arctan2(np.sin(traj.travel_yaw[lo:hi + 1] - thg), np.cos(traj.travel_yaw[lo:hi + 1] - thg)))
            s = traj.s[lo:hi + 1]
            ok = (np.abs(off) <= float(dock_line_tol_m)) & (dyaw <= float(dock_line_heading_rad)) & (s >= s[-1] - float(dock_zone_m))
            j = len(s) - 1
            while j > 0 and ok[j - 1]:
                j -= 1
            s_start = float(s[j])
            starts.append(s_start if float(s[-1]) - s_start >= float(dock_min_zone_m) else None)
        self.dock_start_s = starts
        self.in_dock = False
        self._dock_hold: Optional[float] = None
        self._dock_bias = 0.0
        self._dock_crab = 0.0
        self.dock_use_bias = True
        super().__init__(traj, geom, **kw)

    def _steer(self, st, lo, hi, d):
        zs = self.dock_start_s[self.seg]
        t = self.traj
        if zs is None or self.phase != TRACK or float(t.s[self.idx]) < zs:
            self.in_dock = False
            return super()._steer(st, lo, hi, d)
        if not self.in_dock:
            # 들어오는 순간 기준 제어기가 외란을 메우던 곡률 (LQI 적분 · MPC 외란 추정 · Stanley 적분) 을 이어받아 더함
            self._dock_bias = self.disturbance_curvature(d) if self.dock_use_bias else 0.0
            self._dock_crab = self.crab_angle(d) if self.dock_use_bias else 0.0
        self.in_dock = True
        travel = st.heading if d == FORWARD else st.heading + math.pi
        move = travel + self._dock_crab           # 실제로 움직이는 방향 (옆 미끄럼 추정만큼)
        xg, yg, thg = float(t.x[hi]), float(t.y[hi]), float(t.travel_yaw[hi])
        dx, dy = xg - st.x, yg - st.y
        rho = math.hypot(dx, dy)
        phi = math.atan2(dy, dx)
        alpha = wrap_pi(phi - move)
        beta = wrap_pi(thg - phi)
        e, _ = self._lateral(st.x, st.y, self.idx)
        psi_e = wrap_pi(float(t.travel_yaw[self.idx]) - travel)
        if abs(alpha) > 0.5 * math.pi:          # 끝을 지나침: 조향 유지 (곧 STOP)
            raw = self._dock_hold if self._dock_hold is not None else d * 0.0
            return raw, (st.x, st.y), (xg, yg), e, psi_e
        kappa = (self.dock_k_alpha * alpha + self.dock_k_beta * beta) / max(rho, self.dock_rho_min) + self._dock_bias
        raw = d * math.atan(self.geom.wheelbase_m * kappa)
        self._dock_hold = raw
        return raw, (st.x, st.y), (xg, yg), e, psi_e


def _dock_class(base):
    return type(base.__name__.replace("Tracker", "DockTracker"), (PostureDockMixin, base), {"name": base.name + "_dock"})


StanleyDockTracker = _dock_class(StanleyTracker)
LqiDockTracker = _dock_class(LqiTracker)
MpcDockTracker = _dock_class(MpcTracker)


CONTROLLERS = {
    "pure_pursuit": PurePursuitTracker, "stanley": StanleyTracker, "lqi": LqiTracker, "mpc": MpcTracker,
    "stanley_dock": StanleyDockTracker, "lqi_dock": LqiDockTracker, "mpc_dock": MpcDockTracker,
}


def make_tracker(name: str, traj: Trajectory, geom: ForkliftGeometry, cfg: Dict) -> PathTracker:
    if name not in CONTROLLERS:
        raise KeyError(f"제어기 이름: {sorted(CONTROLLERS)}")
    ctrl_cfg = cfg.get("controllers") or {}
    if name.endswith("_dock"):
        gains = dict(ctrl_cfg.get(name[:-len("_dock")]) or {})
        gains.update({f"dock_{k}": v for k, v in (ctrl_cfg.get("dock") or {}).items()})
    else:
        gains = dict(ctrl_cfg.get(name) or {})
    tr = cfg.get("tracking") or {}
    common = dict(
        v_min=float((cfg.get("speed") or {}).get("min_mps", 0.08)),
        goal_tol_m=float(tr.get("goal_tol_m", 0.05)),
        stop_speed_mps=float(tr.get("stop_speed_mps", 0.03)),
        align_tol_rad=float(tr.get("align_tol_rad", 0.05)),
        align_timeout_s=float(tr.get("align_timeout_s", 3.0)),
    )
    return CONTROLLERS[name](traj, geom, **{k: float(v) for k, v in gains.items()}, **common)
