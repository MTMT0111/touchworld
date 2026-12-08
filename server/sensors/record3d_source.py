from __future__ import annotations
import math
import time
import numpy as np
from server.sensors.sources import SensorFrame
from server.world_core.voxel_memory import quat_to_rotmat


def arkit_pose_to_world_points(
    pts_arkit_cam: np.ndarray,
    pose_qwxyz: tuple[float, float, float, float],
    user_pos_xyz: np.ndarray,
) -> tuple[np.ndarray, float]:
    """
    将 ARKit 相机局部点云 (N, 3) 经 6DoF 姿态四元数旋转并平移至 TouchWorld 世界系 (+X前, +Y左, +Z上)。
    ARKit 局部系为 +X右, +Y上, -Z前；通过基变换矩阵映射到 TouchWorld 重力对齐系。
    """
    # ARKit 坐标系 (+X右, +Y上, -Z前) -> TouchWorld (+X前, +Y左, +Z上)
    basis_arkit_to_tw = np.array([
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ], dtype=np.float64)
    r_arkit = quat_to_rotmat(*pose_qwxyz)
    r_tw = basis_arkit_to_tw @ r_arkit @ basis_arkit_to_tw.T
    pts_tw_local = np.stack([-pts_arkit_cam[:, 2], -pts_arkit_cam[:, 0], pts_arkit_cam[:, 1]], axis=1)
    pts_world = (pts_tw_local @ r_tw.T) + user_pos_xyz[None, :]
    fwd = r_tw @ np.array([1.0, 0.0, 0.0], dtype=np.float64)
    yaw_rad = math.atan2(float(fwd[1]), float(fwd[0]))
    return pts_world.astype(np.float32), yaw_rad


class Record3DLiDARSource:
    """
    iPhone 12 Pro - 16 Pro (LiDAR + ARKit VIO) 实时流接入适配器
    依赖官方开源库: pip install record3d (https://github.com/marek-simonik/record3d/)
    支持同时拉取深度图、LiDAR 三级置信度图 (0=低, 1=中, 2=高) 与 ARKit 6DoF 相机位姿矩阵。
    """

    def __init__(self, max_points: int = 4000, max_depth_m: float = 3.5):
        self.max_points = max_points
        self.max_depth_m = max_depth_m
        self._app = None
        self._latest_frame: SensorFrame | None = None

    def connect(self, dev_idx: int = 0) -> None:
        import record3d  # 延迟导入，便于无 iPhone 环境做离线回放测试

        devs = record3d.Record3DStream.get_connected_devices()
        if not devs:
            raise RuntimeError("未检测到 USB 连接的 iPhone Record3D 设备，请检查数据线与 App 推流开关")
        self._app = record3d.Record3DStream()
        self._app.on_new_frame = self._on_new_frame
        self._app.connect(devs[dev_idx])

    def _on_new_frame(self) -> None:
        if self._app is None:
            return
        ts = time.monotonic()
        depth = self._app.get_depth_frame()          # (H, W) meters
        conf = self._app.get_confidence_frame()      # (H, W) {0, 1, 2}
        intr = self._app.get_intrinsic_mat()         # 3x3 K
        pose = self._app.get_camera_pose()           # ARKit qx,qy,qz,qw, tx,ty,tz

        h, w = depth.shape
        step = max(1, int(np.sqrt((h * w) / self.max_points)))
        d_sub = depth[::step, ::step]
        c_sub = conf[::step, ::step].astype(np.float32) / 2.0

        us, vs = np.meshgrid(np.arange(0, w, step), np.arange(0, h, step))
        valid = (d_sub > 0.25) & (d_sub <= self.max_depth_m)
        z_c = d_sub[valid]
        x_c = (us[valid] - intr[0, 2]) * z_c / intr[0, 0]
        y_c = (vs[valid] - intr[1, 2]) * z_c / intr[1, 1]

        # ARKit 相机系转 TouchWorld 局部重力对齐世界系 (+X前, +Y左, +Z上)
        pts_arkit = np.stack([x_c, -y_c, -z_c], axis=1).astype(np.float64)
        user_pos = np.array([pose.tz, -pose.tx, pose.ty], dtype=np.float64)
        pts_world, cam_yaw = arkit_pose_to_world_points(
            pts_arkit, (pose.qw, pose.qx, pose.qy, pose.qz), user_pos
        )

        self._latest_frame = SensorFrame(
            timestamp=ts,
            user_pos_xyz=user_pos,
            camera_yaw_rad=cam_yaw,
            points_world=pts_world,
            point_conf=np.clip(c_sub[valid], 0.05, 1.0),
            glass_boxes_xy=[],
        )

    def read_latest(self) -> SensorFrame | None:
        return self._latest_frame
