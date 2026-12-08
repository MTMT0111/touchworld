from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np


@dataclass
class SectorQueryResult:
    col_index: int        # -1=左, 0=中, +1=右
    terrain: str          # "CLEAR" | "RAMP" | "STEP_UP" | "STEP_DOWN" | "OBSTACLE"
    distance_m: float     # 最近特征距离 [0.4, 3.5]
    slope_deg: float      # 局部坡度倾角
    step_delta_m: float   # 高程跃变梯度 (正为上台阶, 负为下台阶/深坑)
    c_depth: float        # 传感器红外/LiDAR有效回波置信度 [0.0, 1.0]
    s_glass: float        # 慢通路玻璃/镜面反光语义先验 {0.0, 1.0}
    last_seen_ts: float   # 最后一次有效观测时间戳
    ttc_risk: bool = False
    ttc_min_dist_m: float = 9.9


def quat_to_rotmat(qw: float, qx: float, qy: float, qz: float) -> np.ndarray:
    """单位四元数转 3x3 旋转矩阵 R_WH (右手重力对齐世界系: +X前, +Y左, +Z上)"""
    n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if n < 1e-8:
        return np.eye(3, dtype=np.float64)
    qw, qx, qy, qz = qw / n, qx / n, qy / n, qz / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),     2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw),     1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw),     2 * (qy * qz + qx * qw),     1 - 2 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


class PersistentVoxelWorld:
    """
    双尺度持久空间世界核 (WorldCore 近身微地形层)
    以 10cm 柱状体素网格维护 7m x 7m 局部物理空间：
    分别记录每格地表最低高程 height_m 与柱内垂直厚度 z_span_m (解耦高处台阶踏面与垂直立柱硬障碍)。
    相机移开视线后，先前观测到的台阶、无障碍坡道与立柱仍驻留在世界坐标系 F_W 内。
    """

    def __init__(
        self,
        voxel_size: float = 0.10,
        half_extent: float = 3.50,
        ramp_min_deg: float = 5.0,
        ramp_max_deg: float = 15.0,
        step_thresh_m: float = 0.10,
        obstacle_height_m: float = 0.40,
    ):
        self.voxel_size = voxel_size
        self.half_extent = half_extent
        self.ramp_min_deg = ramp_min_deg
        self.ramp_max_deg = ramp_max_deg
        self.step_thresh_m = step_thresh_m
        self.obstacle_height_m = obstacle_height_m

        self.grid_n = int(round((2.0 * half_extent) / voxel_size))  # 70 x 70
        self.origin_xy = np.array([-half_extent, -half_extent], dtype=np.float64)

        shape = (self.grid_n, self.grid_n)
        self.log_odds = np.zeros(shape, dtype=np.float32)
        self.height_m = np.zeros(shape, dtype=np.float32)
        self.z_span_m = np.zeros(shape, dtype=np.float32)
        self.c_depth = np.ones(shape, dtype=np.float32)
        self.s_glass = np.zeros(shape, dtype=np.float32)
        self.last_seen = np.full(shape, -100.0, dtype=np.float64)
        self.observed = np.zeros(shape, dtype=bool)

    def reset(self) -> None:
        """清空当前局部体素世界核"""
        self.origin_xy = np.array([-self.half_extent, -self.half_extent], dtype=np.float64)
        self.log_odds.fill(0.0)
        self.height_m.fill(0.0)
        self.z_span_m.fill(0.0)
        self.c_depth.fill(1.0)
        self.s_glass.fill(0.0)
        self.last_seen.fill(-100.0)
        self.observed.fill(False)

    def recenter_if_needed(self, user_xy: np.ndarray) -> None:
        """当行人移动超过 0.5m 时平移滑动体素窗口，保留重叠区的全部历史三维记忆"""
        center_xy = self.origin_xy + self.half_extent
        delta = user_xy[:2] - center_xy
        shift_cells = np.trunc(delta / self.voxel_size).astype(int)
        sx, sy = int(shift_cells[0]), int(shift_cells[1])
        if abs(sx) < 5 and abs(sy) < 5:
            return

        self.origin_xy += shift_cells * self.voxel_size
        for arr, fill in [
            (self.log_odds, 0.0),
            (self.height_m, 0.0),
            (self.z_span_m, 0.0),
            (self.c_depth, 1.0),
            (self.s_glass, 0.0),
            (self.last_seen, -100.0),
            (self.observed, False),
        ]:
            shifted = np.full_like(arr, fill)
            src_x0 = max(0, sx)
            src_x1 = min(self.grid_n, self.grid_n + sx)
            dst_x0 = max(0, -sx)
            dst_x1 = min(self.grid_n, self.grid_n - sx)

            src_y0 = max(0, sy)
            src_y1 = min(self.grid_n, self.grid_n + sy)
            dst_y0 = max(0, -sy)
            dst_y1 = min(self.grid_n, self.grid_n - sy)

            if src_x1 > src_x0 and src_y1 > src_y0:
                shifted[dst_x0:dst_x1, dst_y0:dst_y1] = arr[src_x0:src_x1, src_y0:src_y1]
            arr[:] = shifted

    def integrate_point_cloud(
        self,
        points_world: np.ndarray,
        point_conf: np.ndarray,
        user_pos: np.ndarray,
        timestamp: float,
        glass_boxes_xy: list[tuple[float, float, float, float]] | None = None,
    ) -> None:
        """向量化融合一帧世界坐标系点云 (N, 3) 与置信度 (N,)"""
        self.recenter_if_needed(user_pos)
        if points_world.shape[0] == 0:
            return

        idx = np.floor((points_world[:, :2] - self.origin_xy) / self.voxel_size).astype(np.int32)
        valid = (
            (idx[:, 0] >= 0) & (idx[:, 0] < self.grid_n) &
            (idx[:, 1] >= 0) & (idx[:, 1] < self.grid_n)
        )
        pts = points_world[valid]
        conf = point_conf[valid]
        idx = idx[valid]
        if pts.shape[0] == 0:
            return

        ix, iy = idx[:, 0], idx[:, 1]
        z = pts[:, 2].astype(np.float32)

        flat = ix * self.grid_n + iy
        order = np.argsort(flat)
        flat_sorted = flat[order]
        z_sorted = z[order]
        c_sorted = conf[order].astype(np.float32)

        unique_cells, start_idx, counts = np.unique(flat_sorted, return_index=True, return_counts=True)
        ux = unique_cells // self.grid_n
        uy = unique_cells % self.grid_n

        z_min = np.minimum.reduceat(z_sorted, start_idx)
        z_max = np.maximum.reduceat(z_sorted, start_idx)
        z_sum = np.add.reduceat(z_sorted, start_idx)
        c_sum = np.add.reduceat(c_sorted, start_idx)

        z_mean = z_sum / counts
        c_mean = c_sum / counts
        span = z_max - z_min  # 同一体素内的垂直立面跨度 (墙体/柱子 > 0.40m，台阶踏面/斜坡接近 0)

        prev_obs = self.observed[ux, uy]
        alpha = np.where(prev_obs, 0.65, 1.0).astype(np.float32)
        self.height_m[ux, uy] = (1.0 - alpha) * self.height_m[ux, uy] + alpha * z_mean
        self.z_span_m[ux, uy] = np.where(prev_obs, np.maximum(self.z_span_m[ux, uy] * 0.85, span), span)
        self.c_depth[ux, uy] = c_mean
        self.last_seen[ux, uy] = timestamp
        self.observed[ux, uy] = True

        occ_hit = span > 0.40
        self.log_odds[ux, uy] = np.clip(
            self.log_odds[ux, uy] + np.where(occ_hit, 0.85, -0.35), -3.0, 4.0
        )

        if glass_boxes_xy:
            for (x0, y0, x1, y1) in glass_boxes_xy:
                gx0 = max(0, int((x0 - self.origin_xy[0]) / self.voxel_size))
                gx1 = min(self.grid_n, int((x1 - self.origin_xy[0]) / self.voxel_size) + 1)
                gy0 = max(0, int((y0 - self.origin_xy[1]) / self.voxel_size))
                gy1 = min(self.grid_n, int((y1 - self.origin_xy[1]) / self.voxel_size) + 1)
                if gx1 > gx0 and gy1 > gy0:
                    self.s_glass[gx0:gx1, gy0:gy1] = 1.0
                    self.last_seen[gx0:gx1, gy0:gy1] = timestamp
                    self.observed[gx0:gx1, gy0:gy1] = True

    def _observed_height_gradients(self) -> tuple[np.ndarray, np.ndarray]:
        """仅在相邻已观测体素之间计算高度梯度，消除未观测边界 0 高程导致的伪悬崖陡坡"""
        h = self.height_m
        obs = self.observed
        inv_v = 1.0 / self.voxel_size

        vx = np.zeros_like(h)
        cx = np.zeros_like(h)
        dx_pair = obs[1:, :] & obs[:-1, :]
        dx_val = np.where(dx_pair, (h[1:, :] - h[:-1, :]) * inv_v, 0.0)
        vx[:-1, :] += dx_val
        cx[:-1, :] += dx_pair
        vx[1:, :] += dx_val
        cx[1:, :] += dx_pair
        gx = np.divide(vx, cx, out=np.zeros_like(h), where=cx > 0)

        vy = np.zeros_like(h)
        cy = np.zeros_like(h)
        dy_pair = obs[:, 1:] & obs[:, :-1]
        dy_val = np.where(dy_pair, (h[:, 1:] - h[:, :-1]) * inv_v, 0.0)
        vy[:, :-1] += dy_val
        cy[:, :-1] += dy_pair
        vy[:, 1:] += dy_val
        cy[:, 1:] += dy_pair
        gy = np.divide(vy, cy, out=np.zeros_like(h), where=cy > 0)
        return gx, gy

    def query_hand_sectors(
        self,
        user_pos: np.ndarray,
        hand_quat_wxyz: tuple[float, float, float, float],
        now: float,
    ) -> list[SectorQueryResult]:
        """基于手背 9 轴 IMU 旋转四元数执行三列扇区射线空间扫掠查询 (-25°, 0°, +25°)"""
        r_wh = quat_to_rotmat(*hand_quat_wxyz)
        fwd_vec = r_wh @ np.array([1.0, 0.0, 0.0], dtype=np.float64)
        base_yaw = math.atan2(fwd_vec[1], fwd_vec[0])

        grad_x, grad_y = self._observed_height_gradients()
        results: list[SectorQueryResult] = []

        for col in (-1, 0, 1):
            ray_yaw = base_yaw - math.radians(col * 25.0)
            dir_xy = np.array([math.cos(ray_yaw), math.sin(ray_yaw)], dtype=np.float64)

            dists = np.arange(0.60, 2.85, 0.08)
            sample_xy = user_pos[:2][None, :] + dists[:, None] * dir_xy[None, :]
            ix = np.floor((sample_xy[:, 0] - self.origin_xy[0]) / self.voxel_size).astype(int)
            iy = np.floor((sample_xy[:, 1] - self.origin_xy[1]) / self.voxel_size).astype(int)

            in_bounds = (ix >= 1) & (ix < self.grid_n - 1) & (iy >= 1) & (iy < self.grid_n - 1)
            ix, iy, dists = ix[in_bounds], iy[in_bounds], dists[in_bounds]

            obs_mask = self.observed[ix, iy]
            if not np.any(obs_mask):
                results.append(SectorQueryResult(
                    col_index=col, terrain="CLEAR", distance_m=2.8, slope_deg=0.0,
                    step_delta_m=0.0, c_depth=0.20, s_glass=0.0, last_seen_ts=now - 10.0,
                ))
                continue

            ix_o, iy_o, d_o = ix[obs_mask], iy[obs_mask], dists[obs_mask]
            heights = self.height_m[ix_o, iy_o]
            spans = self.z_span_m[ix_o, iy_o]
            confs = self.c_depth[ix_o, iy_o]
            glass = self.s_glass[ix_o, iy_o]
            seen = self.last_seen[ix_o, iy_o]

            dh_adj = np.diff(heights, prepend=heights[0])
            dd = np.diff(d_o, prepend=d_o[0])
            contiguous = dd <= 0.25
            proj_grad = grad_x[ix_o, iy_o] * dir_xy[0] + grad_y[ix_o, iy_o] * dir_xy[1]
            slope_angles = np.degrees(np.arctan(np.abs(proj_grad)))

            obs_hits = np.where(
                (spans > self.obstacle_height_m)
                | (self.log_odds[ix_o, iy_o] > 0.8)
                | ((np.abs(dh_adj) >= self.obstacle_height_m) & contiguous)
            )[0]
            step_hits = np.where((np.abs(dh_adj) >= self.step_thresh_m) & contiguous)[0]
            ramp_hits = np.where(
                (slope_angles >= self.ramp_min_deg) &
                (slope_angles <= self.ramp_max_deg) &
                (np.abs(dh_adj) < 0.06)
            )[0]

            if obs_hits.size > 0:
                k = int(obs_hits[0])
                end_k = k + 1
                results.append(SectorQueryResult(
                    col_index=col, terrain="OBSTACLE", distance_m=float(d_o[k]),
                    slope_deg=float(slope_angles[k]), step_delta_m=float(spans[k]),
                    c_depth=float(np.min(confs[:end_k])),
                    s_glass=float(np.max(glass[:end_k])),
                    last_seen_ts=float(np.max(seen[:end_k])),
                ))
            elif step_hits.size > 0:
                k = int(step_hits[0])
                end_k = min(len(d_o), max(k + 2, 1))
                delta = float(dh_adj[k])
                results.append(SectorQueryResult(
                    col_index=col,
                    terrain="STEP_UP" if delta > 0 else "STEP_DOWN",
                    distance_m=float(d_o[k]),
                    slope_deg=float(slope_angles[k]),
                    step_delta_m=delta,
                    c_depth=float(np.min(confs[:end_k])),
                    s_glass=float(np.max(glass[:end_k])),
                    last_seen_ts=float(np.max(seen[:end_k])),
                ))
            elif ramp_hits.size >= 3:
                k = int(ramp_hits[0])
                end_k = int(ramp_hits[-1]) + 1
                results.append(SectorQueryResult(
                    col_index=col, terrain="RAMP", distance_m=float(d_o[k]),
                    slope_deg=float(np.mean(slope_angles[ramp_hits])),
                    step_delta_m=float(np.max(np.abs(dh_adj[ramp_hits]))),
                    c_depth=float(np.min(confs[:end_k])),
                    s_glass=float(np.max(glass[:end_k])),
                    last_seen_ts=float(np.max(seen[:end_k])),
                ))
            else:
                results.append(SectorQueryResult(
                    col_index=col, terrain="CLEAR", distance_m=2.8,
                    slope_deg=float(np.max(slope_angles)) if slope_angles.size else 0.0,
                    step_delta_m=0.0,
                    c_depth=float(np.min(confs)),
                    s_glass=float(np.max(glass)),
                    last_seen_ts=float(np.max(seen)),
                ))

        return results

    def export_voxel_snapshot(self, stride: int = 2, max_cells: int = 260) -> list[dict[str, float | str]]:
        """导出轻量化局部体素栅格摘要供数字孪生大屏实时三维渲染"""
        obs_ix, obs_iy = np.where(self.observed[::stride, ::stride])
        if obs_ix.size == 0:
            return []
        ix = obs_ix * stride
        iy = obs_iy * stride
        grad_x, grad_y = self._observed_height_gradients()
        cells: list[dict[str, float | str]] = []
        for x_i, y_i in zip(ix[:max_cells], iy[:max_cells]):
            wx = float(self.origin_xy[0] + (x_i + 0.5) * self.voxel_size)
            wy = float(self.origin_xy[1] + (y_i + 0.5) * self.voxel_size)
            h = float(self.height_m[x_i, y_i])
            sp = float(self.z_span_m[x_i, y_i])
            cd = float(self.c_depth[x_i, y_i])
            sg = float(self.s_glass[x_i, y_i])
            slope = math.degrees(math.atan(math.hypot(float(grad_x[x_i, y_i]), float(grad_y[x_i, y_i]))))
            if sg >= 0.5 or cd < 0.45:
                kind = "glass"
            elif sp > self.obstacle_height_m or self.log_odds[x_i, y_i] > 0.8:
                kind = "obstacle"
            elif abs(h) >= self.step_thresh_m and slope > self.ramp_max_deg:
                kind = "step"
            elif self.ramp_min_deg <= slope <= self.ramp_max_deg and h > 0.02:
                kind = "ramp"
            else:
                kind = "clear"
            cells.append({
                "x": round(wx, 2),
                "y": round(wy, 2),
                "z": round(h, 3),
                "span": round(sp, 3),
                "kind": kind,
            })
        return cells

    def compute_safe_corridor_yaw(self, user_pos: np.ndarray, heading_yaw: float) -> tuple[float, bool]:
        """拟合前方 ±40° 范围内最宽净空中心线方向，支撑高德式静默虚拟盲道纠偏"""
        candidate_offsets = np.linspace(-40.0, 40.0, 17)
        best_offset = 0.0
        best_score = -1e9
        for off_deg in candidate_offsets:
            ang = heading_yaw + math.radians(float(off_deg))
            d_vec = np.array([math.cos(ang), math.sin(ang)])
            dists = np.arange(0.6, 2.5, 0.15)
            pts = user_pos[:2][None, :] + dists[:, None] * d_vec[None, :]
            ix = np.floor((pts[:, 0] - self.origin_xy[0]) / self.voxel_size).astype(int)
            iy = np.floor((pts[:, 1] - self.origin_xy[1]) / self.voxel_size).astype(int)
            valid = (ix >= 0) & (ix < self.grid_n) & (iy >= 0) & (iy < self.grid_n)
            ix, iy, dists = ix[valid], iy[valid], dists[valid]
            if ix.size == 0:
                continue
            heights = self.height_m[ix, iy]
            dh = np.diff(heights, prepend=heights[0])
            blocked = (self.z_span_m[ix, iy] > 0.35) | (np.abs(dh) >= self.step_thresh_m)
            free_dist = float(dists[np.argmax(blocked)]) if np.any(blocked) else 2.5
            score = free_dist - 0.012 * abs(float(off_deg))
            if score > best_score:
                best_score = score
                best_offset = float(off_deg)
        has_clear_path = best_score >= 1.5
        return heading_yaw + math.radians(best_offset), has_clear_path
