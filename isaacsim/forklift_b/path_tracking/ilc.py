"""반복 학습 제어 (ILC): 같은 경로를 되풀이할 때 앞 주행의 옆 오차로 경로 표본별 조향 앞먹임을 고칩니다.

  ff_{j+1}(s) = Q[ ff_j(s) - gamma * e_j(s + lead) ]

- e_j(s): j 번째 주행에서 경로 표본 s 근처를 지날 때의 옆 오차 (추종 구간만, 진행 방향 왼쪽 +)
- lead: 조향이 옆 오차로 나타나기까지의 거리 (조향 → 방향 → 옆 위치, 두 번 적분이라 앞의 오차를 봄)
- Q: 호 길이 가우시안 평활 (sigma_m). 높은 공간 주파수를 잘라 반복이 발산하지 않게 함
- ff 는 진행 방향 기준 조향각 (rad) 이고 PathTracker.ff 로 어느 제어기에나 더해짐 (전진 · 후진 모두)

되풀이되는 오차 (곡률이 바뀌는 곳의 늦음, 조향 지연, 일정한 치우침) 를 지우고, 되풀이되지 않는 오차 (잡음 · 출발 자세 차이) 는 못 지웁니다.
경로가 매번 다르면 (무작위 출발의 A* 경로) 쓸 수 없고, 같은 길을 되풀이하는 구간 (팔레트 진입 등) 에 맞습니다.
참고: Bristow et al., "A survey of iterative learning control" (IEEE Control Systems 2006).
"""
from __future__ import annotations

from typing import Dict, Optional

import numpy as np

from forklift_b.path_tracking.path_gen import Trajectory
from forklift_b.path_tracking.trackers import TRACK


def _gauss_smooth(v: np.ndarray, sigma_samples: float) -> np.ndarray:
    if sigma_samples <= 0.5 or v.size < 3:
        return v.copy()
    r = int(np.ceil(3.0 * sigma_samples))
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma_samples) ** 2)
    k /= k.sum()
    pad = np.concatenate([np.full(r, v[0]), v, np.full(r, v[-1])])
    return np.convolve(pad, k, mode="valid")


def error_by_sample(traj: Trajectory, log: Dict, err: Dict) -> np.ndarray:
    """경로 표본마다 옆 오차 평균 (추종 구간만). 지나지 않은 표본은 같은 구간 안에서 선형 보간, 그래도 없으면 0."""
    n = traj.n
    acc = np.zeros(n)
    cnt = np.zeros(n)
    track = np.asarray(log["phase"]) == TRACK
    idx = np.asarray(err["idx"])[track]
    np.add.at(acc, idx, np.asarray(err["cte"])[track])
    np.add.at(cnt, idx, 1.0)
    out = np.zeros(n)
    for lo, hi in traj.segment_ranges:
        sel = np.arange(lo, hi + 1)
        have = cnt[sel] > 0
        if not have.any():
            continue
        vals = acc[sel][have] / cnt[sel][have]
        out[sel] = np.interp(traj.s[sel], traj.s[sel][have], vals)
    return out


def ilc_update(traj: Trajectory, log: Dict, err: Dict, ff: Optional[np.ndarray], *, gain: float = 1.0,
               lead_m: float = 1.0, sigma_m: float = 0.4, ff_limit_rad: float = 0.3) -> np.ndarray:
    ff = np.zeros(traj.n) if ff is None else np.asarray(ff, float).copy()
    e = error_by_sample(traj, log, err)
    ds = float(np.median(np.diff(traj.s))) if traj.n > 1 else 0.05
    new = ff.copy()
    for lo, hi in traj.segment_ranges:
        s = traj.s[lo:hi + 1]
        e_lead = np.interp(s + lead_m, s, e[lo:hi + 1])
        seg = ff[lo:hi + 1] - gain * e_lead
        new[lo:hi + 1] = _gauss_smooth(seg, sigma_m / max(ds, 1e-6))
    return np.clip(new, -ff_limit_rad, ff_limit_rad)


def ilc_settings(cfg: Dict) -> Dict:
    c = cfg.get("ilc") or {}
    return {"gain": float(c.get("gain", 1.0)), "lead_m": float(c.get("lead_m", 1.0)),
            "sigma_m": float(c.get("sigma_m", 0.4)), "ff_limit_rad": float(c.get("ff_limit_rad", 0.3))}
