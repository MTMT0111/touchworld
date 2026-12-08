from __future__ import annotations
import time
import numpy as np
from server.sensors.sources import SensorFrame


class RealSenseD435iSource:
    """
    Intel RealSense D435i 深度相机接入适配器
    通过局部窗口有效非零深度像素占比实时估计红外散斑回波置信度 c_depth ∈ [0, 1]，
    直接支撑无框玻璃门与强反光积水盲区的 TrustGuard 识别。
    """

    def __init__(self, width: int = 640, height: int = 480, fps: int = 30, max_depth_m: float = 3.5):
        self.width = width
        self.height = height
        self.fps = fps
        self.max_depth_m = max_depth_m
        self._pipe = None
        self._scale = 0.001
        self._intr = None

    def start(self) -> None:
        import pyrealsense2 as rs

        self._pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
        profile = self._pipe.start(cfg)
        depth_sensor = profile.get_device().first_depth_sensor()
        self._scale = depth_sensor.get_depth_scale()
        vsp = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        self._intr = vsp.get_intrinsics()

    def stop(self) -> None:
        if self._pipe is not None:
            try:
                self._pipe.stop()
            finally:
                self._pipe = None

    def __enter__(self) -> RealSenseD435iSource:
        self.start()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.stop()

    def poll_frame(self, user_pos_xyz: np.ndarray, camera_yaw_rad: float = 0.0) -> SensorFrame | None:
        if self._pipe is None or self._intr is None:
            return None
        frames = self._pipe.wait_for_frames(timeout_ms=50)
        depth_frame = frames.get_depth_frame()
        if not depth_frame:
            return None

        raw = np.asanyarray(depth_frame.get_data()).astype(np.float32) * self._scale
        # 8x8 块降采样同时统计每块红外有效回波率 (0 值代表红外穿透或镜面丢失)
        bh, bw = self.height // 8, self.width // 8
        blocks = raw[: bh * 8, : bw * 8].reshape(bh, 8, bw, 8)
        valid_mask = (blocks > 0.25) & (blocks <= self.max_depth_m)
        echo_ratio = valid_mask.mean(axis=(1, 3)).astype(np.float32)
        mean_depth = np.where(
            valid_mask.sum(axis=(1, 3)) > 0,
            (blocks * valid_mask).sum(axis=(1, 3)) / np.maximum(1, valid_mask.sum(axis=(1, 3))),
            2.0,
        ).astype(np.float32)

        us, vs = np.meshgrid(np.arange(bw) * 8 + 4, np.arange(bh) * 8 + 4)
        keep = mean_depth <= self.max_depth_m
        z_c = mean_depth[keep]
        x_c = (us[keep] - self._intr.ppx) * z_c / self._intr.fx
        y_c = (vs[keep] - self._intr.ppy) * z_c / self._intr.fy

        c_y, s_y = np.cos(camera_yaw_rad), np.sin(camera_yaw_rad)
        wx = c_y * z_c - s_y * (-x_c) + user_pos_xyz[0]
        wy = s_y * z_c + c_y * (-x_c) + user_pos_xyz[1]
        wz = -y_c + user_pos_xyz[2]

        pts_world = np.stack([wx, wy, wz], axis=1).astype(np.float32)
        return SensorFrame(
            timestamp=time.monotonic(),
            user_pos_xyz=user_pos_xyz.copy(),
            camera_yaw_rad=camera_yaw_rad,
            points_world=pts_world,
            point_conf=echo_ratio[keep],
            glass_boxes_xy=[],
        )
