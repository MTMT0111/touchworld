from __future__ import annotations

import asyncio
import json
import math
import socket
import time
import numpy as np

from server.config.loader import TouchWorldConfig, load_config
from server.interaction.haptic_encoder import HapticWaveformEncoder
from server.interaction.mode_fsm import (
    AdaptiveCalibrationSession,
    InteractionMode,
    TouchWorldModeFSM,
)
from server.interaction.semantic_assistant import SemanticQueryAssistant
from server.interaction.trust_guard import EpistemicTrustGuard
from server.sensors.sources import ScenarioStreamSource, build_entrance_stairs_and_ramp_cloud
from server.world_core.breadcrumbs import SpatialBreadcrumbTrail
from server.world_core.dynamic_tracker import CounterfactualDynamicTracker
from server.world_core.voxel_memory import PersistentVoxelWorld


class TouchWorldRuntimeEngine:
    """
    TouchWorld 上位机 50Hz 实时闭环调度引擎
    统一支持：YAML 配置加载、ESP32-S3 双向 UDP (20B/24B CRC8)、
    系统-1 持久体素几何核、系统-2 十字语义定位与 30s 皮肤敏感度校准。
    """

    def __init__(
        self,
        glove_ip: str | None = None,
        glove_port: int | None = None,
        listen_port: int | None = None,
        config: TouchWorldConfig | None = None,
    ):
        self.config = config or load_config()
        self.glove_addr = (
            glove_ip or self.config.network.glove_ip,
            int(glove_port or self.config.network.glove_port),
        )
        self.listen_port = int(
            listen_port if listen_port is not None else self.config.network.host_listen_port
        )

        wc = self.config.world_core
        tg = self.config.trust_guard
        ic = self.config.interaction
        cal = self.config.calibration

        self.world = PersistentVoxelWorld(
            voxel_size=wc.voxel_size_m,
            half_extent=wc.half_extent_m,
            ramp_min_deg=wc.ramp_min_deg,
            ramp_max_deg=wc.ramp_max_deg,
            step_thresh_m=wc.step_height_thresh_m,
            obstacle_height_m=wc.obstacle_height_m,
        )
        self.breadcrumbs = SpatialBreadcrumbTrail(
            step_m=ic.breadcrumb_step_m,
            max_length_m=ic.breadcrumb_max_m,
        )
        self.tracker = CounterfactualDynamicTracker(
            horizon_sec=ic.ttc_horizon_sec,
            safe_dist_m=ic.ttc_safe_dist_m,
        )
        self.trust_guard = EpistemicTrustGuard(
            u_thresh=tg.u_thresh,
            tau_0=tg.tau_0_sec,
            lambda_decay=tg.lambda_decay,
        )
        self.fsm = TouchWorldModeFSM(
            corridor_yaw_tol_deg=ic.corridor_yaw_tol_deg,
            hover_trigger_sec=ic.hover_trigger_sec,
            magnet_lock_deg=ic.magnet_lock_deg,
        )
        self.encoder = HapticWaveformEncoder(
            trust_guard=self.trust_guard,
            gains_lcr=(cal.gain_left, cal.gain_center, cal.gain_right),
            min_floor_rtp=cal.min_floor_rtp,
        )
        self.semantic = SemanticQueryAssistant()
        self.calib_session = AdaptiveCalibrationSession()
        self.scenario_source = ScenarioStreamSource("stairs")

        self.user_pos = np.array([0.0, 0.0, 0.0], dtype=np.float64)
        self.hand_quat = (1.0, 0.0, 0.0, 0.0)
        self.vbat_mv = 4060
        self.imu_accuracy = 3
        self.scenario_name = "stairs"
        self.head_turned_away = False
        self.auto_sweep = False
        self.last_observed_ts = 0.0
        self.last_voice_reply = ""
        self.last_status_notice = ""

        # 双向 UDP 遥测统计与看门狗测试窗口
        self._udp_sock: socket.socket | None = None
        self.uplink_rx_count = 0
        self.downlink_tx_count = 0
        self.crc_errors = 0
        self.last_uplink_ts = -10.0
        self.watchdog_until_ts = -1.0
        self.last_step_latency_ms = 0.0
        self.last_downlink_bytes = b""
        self.latest_twin_snapshot: dict = {}

    def open_udp_socket(self, bind_host: str = "0.0.0.0") -> None:
        if self._udp_sock is not None:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setblocking(False)
        sock.bind((bind_host, self.listen_port))
        self._udp_sock = sock

    def close_udp_socket(self) -> None:
        if self._udp_sock is not None:
            try:
                self._udp_sock.close()
            finally:
                self._udp_sock = None

    def poll_uplink_udp(self, now: float) -> list[int]:
        """非阻塞读取所有挂起的 24-Byte 上行遥测帧并派发按键事件"""
        if self._udp_sock is None:
            return []
        events: list[int] = []
        while True:
            try:
                data, addr = self._udp_sock.recvfrom(64)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                up = self.encoder.parse_uplink_frame(data)
            except ValueError:
                self.crc_errors += 1
                continue
            self.glove_addr = (addr[0], self.glove_addr[1])
            self.hand_quat = up.quat_wxyz
            self.vbat_mv = up.vbat_mv
            self.imu_accuracy = up.imu_accuracy
            self.last_uplink_ts = now
            self.uplink_rx_count += 1
            if up.btn_event != 0:
                events.append(up.btn_event)
                self.handle_button_event(up.btn_event, now)
        return events

    def send_downlink_udp(self, pkt: bytes, now: float) -> bool:
        if self._udp_sock is None:
            return False
        if now < self.watchdog_until_ts:
            # 看门狗演练窗期间刻意断流，触发手套 300ms 硬件失效安全模式
            return False
        try:
            self._udp_sock.sendto(pkt, self.glove_addr)
            self.downlink_tx_count += 1
            return True
        except OSError:
            return False

    def set_hand_yaw_deg(self, yaw_deg: float) -> None:
        """设置手掌水平朝向（内部使用世界右手系 +X前 +Y左，正航向角朝左）"""
        half = math.radians(yaw_deg) * 0.5
        self.hand_quat = (math.cos(half), 0.0, 0.0, math.sin(half))

    def get_hand_yaw_rad(self) -> float:
        qw, qx, qy, qz = self.hand_quat
        return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

    def set_scenario(self, scenario: str, now: float = 0.0) -> None:
        self.scenario_source.set_scenario(scenario)
        self.scenario_name = scenario
        self.world.reset()
        self.tracker = CounterfactualDynamicTracker(
            horizon_sec=self.config.interaction.ttc_horizon_sec,
            safe_dist_m=self.config.interaction.ttc_safe_dist_m,
        )
        self.breadcrumbs = SpatialBreadcrumbTrail(
            step_m=self.config.interaction.breadcrumb_step_m,
            max_length_m=self.config.interaction.breadcrumb_max_m,
        )
        self.semantic.clear_landmarks()
        self.user_pos = np.array([0.0, 0.0, 0.0], dtype=np.float64)
        self.set_hand_yaw_deg(0.0)
        self.fsm.magnet_target = None
        self.fsm._hover_since = None
        self.fsm.mode = InteractionMode.PROBE if scenario == "stairs" else InteractionMode.CRUISE
        self.head_turned_away = False
        self.last_observed_ts = now
        self.last_voice_reply = ""

        if scenario == "glass":
            self.semantic.register_landmark("door_handle", np.array([1.48, -0.45, 0.75]))

        sf, dyn = self.scenario_source.step_frame(now, self.user_pos)
        self.world.integrate_point_cloud(
            sf.points_world, sf.point_conf, sf.user_pos_xyz, now, glass_boxes_xy=sf.glass_boxes_xy
        )
        for tid, cat, pos_xy in dyn:
            self.tracker.update_observation(tid, cat, pos_xy, now)
        self.breadcrumbs.record_pose(self.user_pos, self.get_hand_yaw_rad(), now)

    def move_user(self, dx: float, dy: float, now: float) -> None:
        self.user_pos[0] = float(max(-1.2, min(2.3, self.user_pos[0] + dx)))
        self.user_pos[1] = float(max(-1.4, min(1.4, self.user_pos[1] + dy)))
        if self.fsm.mode == InteractionMode.PROBE:
            self.fsm.mode = InteractionMode.CRUISE
            self.fsm._hover_since = None
        self.breadcrumbs.record_pose(self.user_pos, self.get_hand_yaw_rad(), now)

    def handle_button_event(self, btn_evt: int, now: float) -> str | None:
        raw_yaw = self.get_hand_yaw_rad()
        prev_mode = self.fsm.mode
        notice = self.fsm.handle_button_event(
            btn_evt, raw_yaw, start_breadcrumb_cb=self.breadcrumbs.start_return
        )
        if (
            btn_evt == 2
            and prev_mode != InteractionMode.RETURN
            and self.fsm.mode != InteractionMode.RETURN
            and len(self.breadcrumbs.anchors) < 2
        ):
            # 演示兜底：若尚未行走即双击返航，自动补齐一段进场轨迹以展示逆向牵引
            self.breadcrumbs.record_pose(np.array([0.0, 0.0, 0.0]), 0.0, max(0.0, now - 1.0))
            self.breadcrumbs.record_pose(np.array([0.55, -0.35, 0.0]), -0.4, max(0.0, now - 0.5))
            self.user_pos = np.array([1.1, -0.7, 0.0], dtype=np.float64)
            self.breadcrumbs.record_pose(self.user_pos, -0.4, now)
            if self.breadcrumbs.start_return():
                self.fsm.mode = InteractionMode.RETURN
                notice = "原路返航"
        if btn_evt == 1 and self.calib_session.active:
            self.calib_session.step_feedback("cancel")
        if notice:
            self.last_status_notice = notice
        return notice

    def handle_voice_query(self, query: str, now: float) -> dict:
        hand_yaw = self.get_hand_yaw_rad()
        sectors = self.world.query_hand_sectors(self.user_pos, self.hand_quat, now)
        for sec in sectors:
            ray_yaw = hand_yaw - math.radians(sec.col_index * 25.0)
            risk, min_d, _ = self.tracker.evaluate_cpa_risk(self.user_pos[:2], ray_yaw)
            sec.ttc_risk = risk
            sec.ttc_min_dist_m = min_d

        res = self.semantic.resolve_query(
            query=query,
            world=self.world,
            tracker=self.tracker,
            trust_guard=self.trust_guard,
            sectors_lcr=sectors,
            user_pos=self.user_pos,
            hand_yaw_rad=hand_yaw,
            now=now,
        )
        reply = self.fsm.set_voice_query_result(res.label, res.target_xyz, res.voice_reply)
        self.last_voice_reply = reply
        return {
            "label": res.label,
            "voice_reply": reply,
            "source": res.source,
            "target_xyz": res.target_xyz.tolist() if res.target_xyz is not None else None,
        }

    def handle_calib_wizard(self, action: str) -> dict:
        if action == "start":
            status = self.calib_session.start()
            self.fsm.mode = InteractionMode.CALIB
            return status
        status = self.calib_session.step_feedback(action)
        if not self.calib_session.active:
            if self.calib_session.completed:
                rec = status["recommended"]
                self.apply_calibration_patch(rec)
                self.last_status_notice = "30s 校准已应用"
            if self.fsm.mode == InteractionMode.CALIB:
                self.fsm.mode = InteractionMode.CRUISE
        return status

    def apply_calibration_patch(self, patch: dict) -> dict:
        if "u_thresh" in patch:
            self.trust_guard.u_thresh = float(patch["u_thresh"])
        if "tau_0_sec" in patch:
            self.trust_guard.tau_0 = float(patch["tau_0_sec"])
        gl = float(patch.get("gain_left", self.encoder.gains_lcr[0]))
        gc = float(patch.get("gain_center", self.encoder.gains_lcr[1]))
        gr = float(patch.get("gain_right", self.encoder.gains_lcr[2]))
        self.encoder.gains_lcr = (gl, gc, gr)
        if "min_floor_rtp" in patch:
            self.encoder.min_floor_rtp = int(patch["min_floor_rtp"])
        return self.get_calibration_dict()

    def get_calibration_dict(self) -> dict:
        return {
            "u_thresh": round(self.trust_guard.u_thresh, 3),
            "tau_0_sec": round(self.trust_guard.tau_0, 2),
            "gain_left": round(self.encoder.gains_lcr[0], 2),
            "gain_center": round(self.encoder.gains_lcr[1], 2),
            "gain_right": round(self.encoder.gains_lcr[2], 2),
            "min_floor_rtp": int(self.encoder.min_floor_rtp),
        }

    def inject_watchdog_test(self, now: float, duration_sec: float = 1.4) -> None:
        self.watchdog_until_ts = now + duration_sec
        self.last_status_notice = "已注入 300ms 断连看门狗测试"

    def step_scenario_frame(self, now: float) -> None:
        """推进一帧工况传感器输入（若模拟相机移开视线，则冻结静态点云刷新以检验 3.0s 记忆保鲜）"""
        sf, dyn = self.scenario_source.step_frame(now, self.user_pos)
        if not self.head_turned_away:
            self.world.integrate_point_cloud(
                sf.points_world, sf.point_conf, sf.user_pos_xyz, now, glass_boxes_xy=sf.glass_boxes_xy
            )
            self.last_observed_ts = now
        for tid, cat, pos_xy in dyn:
            self.tracker.update_observation(tid, cat, pos_xy, now)
        self.tracker.prune_stale(now)

    def step_once(
        self,
        now: float,
        walking_speed_mps: float = 0.0,
        palm_pitch_deg: float = 0.0,
        include_voxels: bool = False,
    ) -> bytes:
        t0 = time.perf_counter()

        # 1. 读取手掌当前水平朝向角
        hand_yaw = self.get_hand_yaw_rad()

        # 2. 更新四模态交互状态机与轨迹面包屑
        mode = self.fsm.update_motion_context(walking_speed_mps, palm_pitch_deg, now)
        self.breadcrumbs.record_pose(self.user_pos, hand_yaw, now)

        # 3. 执行手背 IMU 三列扇区射线查询并叠加动态目标 2.0s 反事实碰撞风险
        sectors = self.world.query_hand_sectors(self.user_pos, self.hand_quat, now)
        for sec in sectors:
            ray_yaw = hand_yaw - math.radians(sec.col_index * 25.0)
            risk, min_d, _ = self.tracker.evaluate_cpa_risk(self.user_pos[:2], ray_yaw)
            sec.ttc_risk = risk
            sec.ttc_min_dist_m = min_d

        # 4. 计算当前激活模式下的方向牵引误差角
        steering_delta_deg = 0.0
        if mode == InteractionMode.CRUISE:
            corridor_yaw, _ = self.world.compute_safe_corridor_yaw(self.user_pos, hand_yaw)
            steering_delta_deg = self.fsm.compute_steering_delta_deg(hand_yaw, corridor_yaw)
        elif mode == InteractionMode.RETURN:
            ret_yaw, _, arrived = self.breadcrumbs.compute_return_heading(self.user_pos)
            if arrived:
                self.fsm.mode = InteractionMode.CRUISE
                mode = InteractionMode.CRUISE
                self.last_status_notice = "已沿面包屑退回起点"
            else:
                steering_delta_deg = self.fsm.compute_steering_delta_deg(hand_yaw, ret_yaw)
        elif mode == InteractionMode.VOICE_MAGNET and self.fsm.magnet_target is not None:
            vec = self.fsm.magnet_target.pos_xyz[:2] - self.user_pos[:2]
            tgt_yaw = math.atan2(float(vec[1]), float(vec[0]))
            steering_delta_deg = self.fsm.compute_steering_delta_deg(hand_yaw, tgt_yaw)

        # 5. 合成 20 Byte UDP 帧并生成数字孪生快照
        pkt, rtp_9, tremor_mask = self.encoder.synthesize_downlink_frame(
            sectors,
            mode,
            now,
            steering_delta_deg=steering_delta_deg,
            corridor_tol_deg=self.fsm.corridor_yaw_tol_deg,
            magnet_lock_deg=self.fsm.magnet_lock_deg,
            calib_pulse=self.calib_session.current_pulse(),
        )
        self.last_downlink_bytes = pkt
        self.last_step_latency_ms = (time.perf_counter() - t0) * 1000.0

        link_alive = (now - self.last_uplink_ts) <= 0.5 and self.uplink_rx_count > 0
        mem_age = max(0.0, now - self.last_observed_ts)

        snapshot = {
            "ts": round(now, 3),
            "scenario": self.scenario_name,
            "mode": mode.name,
            "mode_id": int(mode),
            "vbat_mv": self.vbat_mv,
            "imu_accuracy": self.imu_accuracy,
            "hand_yaw_deg": round(math.degrees(hand_yaw), 1),
            "steering_delta_deg": round(steering_delta_deg, 1),
            "user_pos": [round(float(self.user_pos[0]), 2), round(float(self.user_pos[1]), 2)],
            "rtp_9": rtp_9,
            "tremor_mask": tremor_mask,
            "downlink_hex": " ".join(f"{b:02X}" for b in pkt),
            "head_turned_away": self.head_turned_away,
            "memory_age_sec": round(mem_age, 2),
            "voice_reply": self.last_voice_reply,
            "notice": self.last_status_notice,
            "watchdog_active": now < self.watchdog_until_ts,
            "latency_ms": round(self.last_step_latency_ms, 3),
            "udp": {
                "link_alive": link_alive,
                "rx_count": self.uplink_rx_count,
                "tx_count": self.downlink_tx_count,
                "crc_errors": self.crc_errors,
            },
            "calibration": self.get_calibration_dict(),
            "calib_wizard": self.calib_session.status(),
            "breadcrumbs": [
                {"x": round(float(a.pos_xyz[0]), 2), "y": round(float(a.pos_xyz[1]), 2)}
                for a in self.breadcrumbs.anchors
            ],
            "magnet_target": (
                {
                    "label": self.fsm.magnet_target.label,
                    "pos": [round(float(v), 2) for v in self.fsm.magnet_target.pos_xyz],
                    "reply": self.fsm.magnet_target.short_voice_reply,
                }
                if self.fsm.magnet_target is not None
                else None
            ),
            "tracked_entities": [
                {
                    "id": tid,
                    "category": cat,
                    "pos": [round(float(st[0]), 2), round(float(st[1]), 2)],
                    "vel": [round(float(st[2]), 2), round(float(st[3]), 2)],
                }
                for tid, st in self.tracker._states.items()
                for cat, _ in [self.tracker._meta[tid]]
            ],
            "sectors": [
                {
                    "col": s.col_index,
                    "terrain": s.terrain,
                    "dist_m": round(s.distance_m, 2),
                    "slope_deg": round(s.slope_deg, 1),
                    "u_t": round(self.trust_guard.compute_uncertainty(s, now), 2),
                    "ttc_risk": s.ttc_risk,
                    "ttc_min_dist_m": round(s.ttc_min_dist_m, 2),
                }
                for s in sectors
            ],
        }
        if include_voxels:
            snapshot["voxels"] = self.world.export_voxel_snapshot()
        self.latest_twin_snapshot = snapshot
        return pkt


async def run_demo_loop(duration_sec: float = 2.0, enable_udp: bool = True) -> None:
    engine = TouchWorldRuntimeEngine()
    if enable_udp:
        try:
            engine.open_udp_socket()
        except OSError:
            pass

    t0 = time.perf_counter()
    frame = build_entrance_stairs_and_ramp_cloud(0.0)
    engine.world.integrate_point_cloud(
        frame.points_world, frame.point_conf, frame.user_pos_xyz, 0.0
    )

    try:
        while (time.perf_counter() - t0) < duration_sec:
            now = time.perf_counter() - t0
            engine.poll_uplink_udp(now)
            pkt = engine.step_once(now, walking_speed_mps=0.0, palm_pitch_deg=0.0)
            engine.send_downlink_udp(pkt, now)
            await asyncio.sleep(0.02)  # 50Hz
    finally:
        engine.close_udp_socket()

    print("Demo loop snapshot:", json.dumps(engine.latest_twin_snapshot, ensure_ascii=False))


if __name__ == "__main__":
    asyncio.run(run_demo_loop(0.5))
