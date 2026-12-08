from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np


@dataclass
class TrackedEntity:
    track_id: int
    category: str          # "pedestrian" | "cyclist" | "ramp_entry" | "door_handle"
    pos_xy: np.ndarray     # 当前世界坐标 [x, y] (m)
    vel_xy: np.ndarray     # 卡尔曼估计平面速度 [vx, vy] (m/s)
    last_ts: float


class CounterfactualDynamicTracker:
    """
    动态实体追踪与动作条件反事实推演器 (What-If Rollout)
    对每个慢通路追踪目标维护二维常速卡尔曼状态 [x, y, vx, vy]^T，
    并在手掌指向角对应虚拟前进动作 a_t = (v_nom, theta_t) 下计算未来 H=2.0s 最小预测会遇距离。
    """

    def __init__(self, horizon_sec: float = 2.0, safe_dist_m: float = 0.85):
        self.horizon_sec = horizon_sec
        self.safe_dist_m = safe_dist_m
        self._states: dict[int, np.ndarray] = {}
        self._covs: dict[int, np.ndarray] = {}
        self._meta: dict[int, tuple[str, float]] = {}

    def update_observation(
        self,
        track_id: int,
        category: str,
        meas_xy: np.ndarray,
        timestamp: float,
    ) -> TrackedEntity:
        z = np.asarray(meas_xy[:2], dtype=np.float64)
        if track_id not in self._states:
            x = np.array([z[0], z[1], 0.0, 0.0], dtype=np.float64)
            p = np.diag([0.05, 0.05, 1.0, 1.0])
        else:
            prev_cat, prev_ts = self._meta[track_id]
            dt = max(1e-3, min(2.0, timestamp - prev_ts))
            f_mat = np.array([
                [1.0, 0.0, dt,  0.0],
                [0.0, 1.0, 0.0, dt ],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ])
            q_mat = np.diag([0.01, 0.01, 0.15, 0.15]) * dt
            h_mat = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
            r_mat = np.diag([0.04, 0.04])

            x_pred = f_mat @ self._states[track_id]
            p_pred = f_mat @ self._covs[track_id] @ f_mat.T + q_mat

            y_res = z - (h_mat @ x_pred)
            s_mat = h_mat @ p_pred @ h_mat.T + r_mat
            k_gain = p_pred @ h_mat.T @ np.linalg.inv(s_mat)

            x = x_pred + k_gain @ y_res
            p = (np.eye(4) - k_gain @ h_mat) @ p_pred

        self._states[track_id] = x
        self._covs[track_id] = p
        self._meta[track_id] = (category, timestamp)
        return TrackedEntity(track_id, category, x[:2].copy(), x[2:].copy(), timestamp)

    def prune_stale(self, now: float, max_age: float = 2.5) -> None:
        stale_ids = [tid for tid, (_, ts) in self._meta.items() if (now - ts) > max_age]
        for tid in stale_ids:
            self._states.pop(tid, None)
            self._covs.pop(tid, None)
            self._meta.pop(tid, None)

    def evaluate_cpa_risk(
        self,
        user_xy: np.ndarray,
        trial_yaw_rad: float,
        nominal_speed_mps: float = 0.95,
    ) -> tuple[bool, float, float]:
        """
        解析求取 τ ∈ [0, H] 上的连续时间最近会遇距离 (Closest Point of Approach, CPA):
        d_min(a_t) = min_{τ ∈ [0, H]} || (p_user + τ v_user) - (p_k + τ v_k) ||_2
        返回: (是否存在交汇碰撞风险, 最小会遇距离 m, 发生时刻 τ_star s)
        """
        v_user = nominal_speed_mps * np.array(
            [math.cos(trial_yaw_rad), math.sin(trial_yaw_rad)], dtype=np.float64
        )
        p_u = np.asarray(user_xy[:2], dtype=np.float64)

        min_dist = 99.0
        best_tau = self.horizon_sec

        for tid, state in self._states.items():
            cat, _ = self._meta[tid]
            if cat not in ("pedestrian", "cyclist", "vehicle"):
                continue
            dp = p_u - state[:2]
            dv = v_user - state[2:]
            dv_norm2 = float(np.dot(dv, dv))
            if dv_norm2 < 1e-6:
                tau = 0.0
            else:
                tau = float(-np.dot(dp, dv) / dv_norm2)
                tau = min(self.horizon_sec, max(0.0, tau))
            dist_at_tau = float(np.linalg.norm(dp + tau * dv))
            if dist_at_tau < min_dist:
                min_dist = dist_at_tau
                best_tau = tau

        return (min_dist < self.safe_dist_m), min_dist, best_tau
