from __future__ import annotations
from collections import deque
from dataclasses import dataclass
import math
import numpy as np


@dataclass
class BreadcrumbAnchor:
    pos_xyz: np.ndarray
    yaw_rad: float
    clearance_m: float
    timestamp: float


class SpatialBreadcrumbTrail:
    """
    Clew 式无信标室内外拓扑面包屑层（动态避障增强版）
    每前进 0.5m 自动落下一个三维位姿锚点，保留最近 150m（300 个节点）；
    双击食指侧键即可激活逆向触觉牵引矢量，带领视障者沿安全走廊退回起点。
    """

    def __init__(self, step_m: float = 0.50, max_length_m: float = 150.0):
        self.step_m = step_m
        self.max_nodes = max(10, int(round(max_length_m / step_m)))
        self.anchors: deque[BreadcrumbAnchor] = deque(maxlen=self.max_nodes)
        self.return_cursor: int = -1

    def record_pose(
        self,
        pos_xyz: np.ndarray,
        yaw_rad: float,
        timestamp: float,
        clearance_m: float = 1.6,
    ) -> bool:
        p = np.asarray(pos_xyz, dtype=np.float64).copy()
        if not self.anchors:
            self.anchors.append(BreadcrumbAnchor(p, yaw_rad, clearance_m, timestamp))
            return True

        dist = float(np.linalg.norm(p[:2] - self.anchors[-1].pos_xyz[:2]))
        if dist >= self.step_m:
            self.anchors.append(BreadcrumbAnchor(p, yaw_rad, clearance_m, timestamp))
            return True
        return False

    def start_return(self) -> bool:
        if len(self.anchors) < 2:
            return False
        self.return_cursor = len(self.anchors) - 2
        return True

    def compute_return_heading(self, current_pos: np.ndarray) -> tuple[float, float, bool]:
        """
        返回: (目标世界航向角 rad, 距离当前锚点距离 m, 是否已抵达起点)
        自动推进锚点游标，实现平滑转弯切角而不死板原地打转。
        """
        if not self.anchors:
            return 0.0, 0.0, True

        if self.return_cursor < 0 or self.return_cursor >= len(self.anchors):
            self.return_cursor = max(0, len(self.anchors) - 2)

        anchors_list = list(self.anchors)
        while self.return_cursor > 0:
            target = anchors_list[self.return_cursor].pos_xyz
            d = float(np.linalg.norm(target[:2] - current_pos[:2]))
            if d < 0.45:
                self.return_cursor -= 1
            else:
                break

        target = anchors_list[self.return_cursor].pos_xyz
        vec = target[:2] - current_pos[:2]
        dist = float(np.linalg.norm(vec))
        arrived = (self.return_cursor == 0) and (dist < 0.40)
        target_yaw = math.atan2(float(vec[1]), float(vec[0])) if dist > 1e-4 else 0.0
        return target_yaw, dist, arrived
