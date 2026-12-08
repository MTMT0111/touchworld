from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np


@dataclass
class SensorFrame:
    timestamp: float
    user_pos_xyz: np.ndarray
    camera_yaw_rad: float
    points_world: np.ndarray
    point_conf: np.ndarray
    glass_boxes_xy: list[tuple[float, float, float, float]]


def build_entrance_stairs_and_ramp_cloud(timestamp: float) -> SensorFrame:
    """
    生成标准黑客松验收工况一：
    正前 1.4m-2.4m 为三级离散上行台阶 (每级高差 15cm)，
    右侧偏 28° (y < -0.45m) 为一条 9.5° 平缓连续无障碍坡道。
    """
    xs = np.linspace(0.5, 2.8, 36)
    ys = np.linspace(-1.6, 1.6, 44)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    pts_x = gx.ravel()
    pts_y = gy.ravel()
    pts_z = np.zeros_like(pts_x)

    # 正前与左侧：离散三级台阶 (x >= 1.35m, y >= -0.35m)
    stair_mask = (pts_x >= 1.35) & (pts_y >= -0.35)
    step_num = np.clip(np.floor((pts_x - 1.35) / 0.32) + 1.0, 0.0, 4.0)
    pts_z[stair_mask] = step_num[stair_mask] * 0.15

    # 右侧：9.5° 连续平滑无障碍坡道 (x >= 1.15m, y < -0.45m)
    ramp_mask = (pts_x >= 1.15) & (pts_y < -0.45)
    slope_tan = math.tan(math.radians(9.5))
    pts_z[ramp_mask] = (pts_x[ramp_mask] - 1.15) * slope_tan

    points = np.stack([pts_x, pts_y, pts_z], axis=1).astype(np.float32)
    conf = np.full(points.shape[0], 0.96, dtype=np.float32)
    return SensorFrame(
        timestamp=timestamp,
        user_pos_xyz=np.array([0.0, 0.0, 0.0]),
        camera_yaw_rad=0.0,
        points_world=points,
        point_conf=conf,
        glass_boxes_xy=[],
    )


def build_frameless_glass_door_cloud(timestamp: float) -> SensorFrame:
    """
    生成标准黑客松验收工况三：
    正前方 1.5m 处存在无框全透明落地玻璃门，红外/LiDAR 散斑穿透导致回波有效率骤降至 0.16。
    """
    xs = np.linspace(0.5, 2.6, 30)
    ys = np.linspace(-1.4, 1.4, 36)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    pts_x, pts_y = gx.ravel(), gy.ravel()
    pts_z = np.zeros_like(pts_x)
    points = np.stack([pts_x, pts_y, pts_z], axis=1).astype(np.float32)

    conf = np.full(points.shape[0], 0.94, dtype=np.float32)
    glass_zone = (pts_x >= 1.25) & (np.abs(pts_y) <= 0.65)
    conf[glass_zone] = 0.16  # 红外穿透/镜面反射导致深度置信度崩塌

    return SensorFrame(
        timestamp=timestamp,
        user_pos_xyz=np.array([0.0, 0.0, 0.0]),
        camera_yaw_rad=0.0,
        points_world=points,
        point_conf=conf,
        glass_boxes_xy=[(1.35, -0.60, 1.65, 0.60)],
    )


def build_pedestrian_corridor_cloud(timestamp: float) -> SensorFrame:
    """
    生成标准黑客松验收工况二：
    正前静默虚拟盲道净空带 (y in [-0.95, 0.95])，右侧有路缘台阶带 (y < -1.15)，
    左前 (2.1m, 1.35m) 存在行道树立柱硬障碍。
    """
    xs = np.linspace(0.4, 3.0, 34)
    ys = np.linspace(-1.5, 1.6, 40)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    pts_x, pts_y = gx.ravel(), gy.ravel()
    pts_z = np.zeros_like(pts_x)

    # 右侧路缘微斜坡/高差边缘
    curb_mask = pts_y < -1.15
    pts_z[curb_mask] = 0.14

    # 左侧行道树立柱 (x≈2.1, y≈1.35)
    tree_dist = np.hypot(pts_x - 2.1, pts_y - 1.35)
    tree_mask = tree_dist < 0.24
    pts_z[tree_mask] = 0.95

    points = np.stack([pts_x, pts_y, pts_z], axis=1).astype(np.float32)
    # 补充立柱底部低点以便在体素中形成垂直 span > 0.40m
    base_ring = np.array(
        [[2.1 + 0.15 * math.cos(a), 1.35 + 0.15 * math.sin(a), 0.02] for a in np.linspace(0, 2 * math.pi, 12)],
        dtype=np.float32,
    )
    points = np.vstack([points, base_ring])
    conf = np.full(points.shape[0], 0.95, dtype=np.float32)

    return SensorFrame(
        timestamp=timestamp,
        user_pos_xyz=np.array([0.0, 0.0, 0.0]),
        camera_yaw_rad=0.0,
        points_world=points,
        point_conf=conf,
        glass_boxes_xy=[],
    )


class ScenarioStreamSource:
    """统一的多工况离线/演示传感器流生成器，支持 stairs / ped / glass 工况与行人动态横穿。"""

    def __init__(self, scenario: str = "stairs"):
        self.scenario = scenario
        self.ped_pos = np.array([2.15, 1.45], dtype=np.float64)
        self.ped_vel = np.array([-0.12, -0.78], dtype=np.float64)
        self._last_ts: float | None = None

    def set_scenario(self, scenario: str) -> None:
        if scenario not in ("stairs", "ped", "glass"):
            raise ValueError(f"Unsupported scenario: {scenario}")
        self.scenario = scenario
        self.ped_pos = np.array([2.15, 1.45], dtype=np.float64)
        self._last_ts = None

    def step_frame(self, timestamp: float, user_pos_xyz: np.ndarray) -> tuple[SensorFrame, list[tuple[int, str, np.ndarray]]]:
        if self.scenario == "stairs":
            sf = build_entrance_stairs_and_ramp_cloud(timestamp)
            dyn: list[tuple[int, str, np.ndarray]] = []
        elif self.scenario == "glass":
            sf = build_frameless_glass_door_cloud(timestamp)
            dyn = []
        else:
            sf = build_pedestrian_corridor_cloud(timestamp)
            dt = 0.02 if self._last_ts is None else max(0.0, min(0.2, timestamp - self._last_ts))
            self.ped_pos = self.ped_pos + self.ped_vel * dt
            if self.ped_pos[1] < -1.45:
                self.ped_pos = np.array([2.25, 1.55], dtype=np.float64)
            dyn = [(42, "pedestrian", self.ped_pos.copy())]

        self._last_ts = timestamp
        sf.user_pos_xyz = np.asarray(user_pos_xyz, dtype=np.float64).copy()
        return sf, dyn
