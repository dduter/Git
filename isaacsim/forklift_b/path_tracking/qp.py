"""작은 볼록 QP 풀이 (numpy 만, OSQP 와 같은 ADMM).

  min 0.5 x' H x + f' x   s.t.  l <= A x <= u

MPC 한 번에 변수 수십 개짜리 문제를 매 주기 풉니다. 제약이 걸리지 않으면 제약 없는 해를 그대로 돌려줍니다.
참고: Stellato et al., "OSQP: an operator splitting solver for quadratic programs" (Math. Prog. Comp. 2020).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class QPResult:
    x: np.ndarray
    y: np.ndarray
    iters: int
    status: str          # "unconstrained" · "solved" · "max_iter"
    prim_res: float
    dual_res: float


def solve_qp(H: np.ndarray, f: np.ndarray, A: np.ndarray, l: np.ndarray, u: np.ndarray, *,
             x0: Optional[np.ndarray] = None, y0: Optional[np.ndarray] = None, rho: float = 0.1,
             sigma: float = 1e-6, alpha: float = 1.6, max_iter: int = 600, eps_abs: float = 1e-6,
             eps_rel: float = 1e-5, adapt_every: int = 25) -> QPResult:
    H = 0.5 * (H + H.T)
    n, m = H.shape[0], A.shape[0]
    # 1) 제약 없는 해가 이미 들어오면 끝
    try:
        x_free = -np.linalg.solve(H, f)
    except np.linalg.LinAlgError:
        x_free = None
    if x_free is not None:
        ax = A @ x_free
        if np.all(ax >= l - 1e-9) and np.all(ax <= u + 1e-9):
            return QPResult(x_free, np.zeros(m), 0, "unconstrained", 0.0, 0.0)
    # 2) ADMM (OSQP). 크기를 맞추려고 H 의 대각 최댓값으로 목적 함수를 나눔
    scale = float(np.max(np.abs(np.diag(H)))) or 1.0
    Hs, fs = H / scale, f / scale
    x = np.clip(x_free, -1e6, 1e6) if (x0 is None and x_free is not None) else (np.zeros(n) if x0 is None else np.array(x0, float))
    z = np.clip(A @ x, l, u)
    y = np.zeros(m) if y0 is None else np.array(y0, float) / scale
    eye_n = np.eye(n)

    def factor(r):
        return np.linalg.cholesky(Hs + sigma * eye_n + r * (A.T @ A))

    Lc = factor(rho)
    status, it = "max_iter", 0
    rp = rd = float("inf")
    for it in range(1, max_iter + 1):
        rhs = sigma * x - fs + A.T @ (rho * z - y)
        xt = np.linalg.solve(Lc.T, np.linalg.solve(Lc, rhs))
        zt = A @ xt
        x = alpha * xt + (1.0 - alpha) * x
        zr = alpha * zt + (1.0 - alpha) * z
        z_new = np.clip(zr + y / rho, l, u)
        y = y + rho * (zr - z_new)
        z = z_new
        if it % 5 == 0 or it == max_iter:
            ax = A @ x
            hx = Hs @ x
            aty = A.T @ y
            rp = float(np.max(np.abs(ax - z)))
            rd = float(np.max(np.abs(hx + fs + aty)))
            ep = eps_abs + eps_rel * max(float(np.max(np.abs(ax))), float(np.max(np.abs(z))))
            ed = eps_abs + eps_rel * max(float(np.max(np.abs(hx))), float(np.max(np.abs(aty))), float(np.max(np.abs(fs))))
            if rp <= ep and rd <= ed:
                status = "solved"
                break
            if it % adapt_every == 0:
                num = rp / max(float(np.max(np.abs(ax))), float(np.max(np.abs(z))), 1e-12)
                den = rd / max(float(np.max(np.abs(hx))), float(np.max(np.abs(aty))), float(np.max(np.abs(fs))), 1e-12)
                new_rho = float(np.clip(rho * np.sqrt(num / max(den, 1e-12)), 1e-6, 1e6))
                if new_rho > 5.0 * rho or new_rho < 0.2 * rho:
                    rho = new_rho
                    Lc = factor(rho)
    return QPResult(x, y * scale, it, status, rp, rd)
