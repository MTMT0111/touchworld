from __future__ import annotations

import asyncio
import base64
import json
import math
import os
from pathlib import Path
import struct
import tempfile
import urllib.request
import numpy as np

from server.config.loader import load_config
from server.gateway.runtime import TouchWorldRuntimeEngine
from server.gateway.standalone_server import StandaloneTwinServer, encode_ws_text_frame, read_ws_frame
from server.gateway.twin_ws_server import TouchWorldGatewayController
from server.interaction.haptic_encoder import (
    DOWNLINK_MAGIC,
    UPLINK_MAGIC,
    HapticWaveformEncoder,
    crc8_poly07,
)
from server.interaction.mode_fsm import (
    InteractionMode,
    TouchWorldModeFSM,
    enforce_ten_char_voice_budget,
)
from server.interaction.trust_guard import EpistemicTrustGuard
from server.sensors.record3d_source import arkit_pose_to_world_points
from server.sensors.sources import (
    build_entrance_stairs_and_ramp_cloud,
    build_frameless_glass_door_cloud,
)
from server.world_core.breadcrumbs import SpatialBreadcrumbTrail
from server.world_core.dynamic_tracker import CounterfactualDynamicTracker
from server.world_core.voxel_memory import PersistentVoxelWorld, SectorQueryResult
from tools.benchmark_and_replay import (
    record_scenario_session,
    replay_session,
    run_latency_benchmark,
)
from tools.virtual_glove import VirtualGloveSimulator


def yaw_deg_to_quat(yaw_deg: float) -> tuple[float, float, float, float]:
    half = math.radians(yaw_deg) * 0.5
    return (math.cos(half), 0.0, 0.0, math.sin(half))


def test_binary_protocol_alignment_and_crc8():
    """验证 20B 下行帧与 24B 上行帧与 ESP32-S3 C++ 结构体字节级对齐"""
    enc = HapticWaveformEncoder()
    sec_clear = SectorQueryResult(0, "CLEAR", 2.5, 0.0, 0.0, 0.95, 0.0, 1.0)
    pkt, rtp, mask = enc.synthesize_downlink_frame(
        [sec_clear, sec_clear, sec_clear], InteractionMode.CRUISE, now=1.0
    )
    assert len(pkt) == 20
    magic, seq, mode = struct.unpack("<HBB", pkt[:4])
    assert magic == DOWNLINK_MAGIC
    assert seq == 1
    assert mode == int(InteractionMode.CRUISE)
    assert crc8_poly07(pkt[:19]) == pkt[19]
    assert sum(rtp) == 0 and mask == 0

    up_body = struct.pack("<HBBffffHB", UPLINK_MAGIC, 7, 2, 1.0, 0.0, 0.0, 0.0, 4120, 3)
    up_pkt = up_body + struct.pack("<B", crc8_poly07(up_body))
    parsed = enc.parse_uplink_frame(up_pkt)
    assert parsed.seq == 7
    assert parsed.btn_event == 2
    assert parsed.vbat_mv == 4120
    assert parsed.imu_accuracy == 3


def test_trust_guard_vetoes_false_clear_on_glass_and_stale_memory():
    """L1 反幻觉对抗测试：红外穿透玻璃门、玻璃语义先验、或超 4.5s 过期记忆必须 100% 触发 9Hz 盲区微颤"""
    guard = EpistemicTrustGuard(u_thresh=0.45, tau_0=3.0, lambda_decay=0.35)
    enc = HapticWaveformEncoder(guard)

    glass_ir_drop = SectorQueryResult(0, "CLEAR", 2.6, 0.0, 0.0, c_depth=0.16, s_glass=0.0, last_seen_ts=10.0)
    glass_sem = SectorQueryResult(0, "CLEAR", 2.6, 0.0, 0.0, c_depth=0.90, s_glass=1.0, last_seen_ts=10.0)
    stale_mem = SectorQueryResult(0, "CLEAR", 2.6, 0.0, 0.0, c_depth=0.90, s_glass=0.0, last_seen_ts=4.2)

    pkt, rtp, tremor_mask = enc.synthesize_downlink_frame(
        [glass_ir_drop, glass_sem, stale_mem], InteractionMode.CRUISE, now=10.0
    )
    assert tremor_mask == 0b111
    assert 35 <= rtp[0] <= 65 and 35 <= rtp[1] <= 65 and 35 <= rtp[2] <= 65


def test_persistent_world_memory_retains_stairs_and_right_ramp_after_head_turn():
    """L2 核心世界模型验证：正前检出台阶、右扫 30° 检出连续缓坡；相机移开视线 1.8s 后回扫记忆不丢失"""
    world = PersistentVoxelWorld()
    sf = build_entrance_stairs_and_ramp_cloud(timestamp=1.0)
    world.integrate_point_cloud(sf.points_world, sf.point_conf, sf.user_pos_xyz, timestamp=1.0)

    front_q = world.query_hand_sectors(np.zeros(3), yaw_deg_to_quat(0.0), now=2.8)
    assert front_q[1].terrain == "STEP_UP"

    right_q = world.query_hand_sectors(np.zeros(3), yaw_deg_to_quat(-30.0), now=2.8)
    terrains_right = {s.terrain for s in right_q}
    assert "RAMP" in terrains_right

    world_glass = PersistentVoxelWorld()
    gf = build_frameless_glass_door_cloud(timestamp=5.0)
    world_glass.integrate_point_cloud(
        gf.points_world, gf.point_conf, gf.user_pos_xyz, timestamp=5.0, glass_boxes_xy=gf.glass_boxes_xy
    )
    gq = world_glass.query_hand_sectors(np.zeros(3), yaw_deg_to_quat(0.0), now=5.2)
    guard = EpistemicTrustGuard()
    is_blind, u_val = guard.is_blind_zone(gq[1], now=5.2)
    assert is_blind and u_val >= 0.75


def test_2x3_equal_power_funneling_and_counterfactual_cpa_and_breadcrumbs():
    """验证 2x3 远近等功率插值单调性、行人横穿 2.0s 反事实预警、10 字语音硬约束与面包屑返航"""
    enc = HapticWaveformEncoder(min_floor_rtp=0)
    near_close, far_close = enc.interpolate_2x3_equal_power(1, 100.0, dist_m=0.85)
    near_mid, far_mid = enc.interpolate_2x3_equal_power(1, 100.0, dist_m=1.65)
    near_far, far_far = enc.interpolate_2x3_equal_power(1, 100.0, dist_m=2.45)
    assert near_close > far_close
    assert abs(near_mid - far_mid) <= 4
    assert far_far > near_far

    tracker = CounterfactualDynamicTracker(horizon_sec=2.0, safe_dist_m=0.85)
    for step in range(6):
        t = step * 0.1
        pos = np.array([1.8 - 0.1 * t, 1.4 - 0.95 * t])
        tracker.update_observation(42, "pedestrian", pos, t)

    risk_fwd, d_fwd, _ = tracker.evaluate_cpa_risk(np.array([0.0, 0.0]), trial_yaw_rad=0.0)
    risk_pass_behind, d_safe, _ = tracker.evaluate_cpa_risk(
        np.array([0.0, 0.0]), trial_yaw_rad=math.radians(38.0)
    )
    assert risk_fwd and d_fwd < 0.85
    assert (not risk_pass_behind) and d_safe >= 0.85

    fsm = TouchWorldModeFSM()
    reply = fsm.set_voice_query_result("door_handle", np.array([1.5, -0.3, 1.0]), "透明玻璃门把手在右侧三十厘米处请小心慢行")
    assert len(enforce_ten_char_voice_budget(reply)) <= 10

    trail = SpatialBreadcrumbTrail(step_m=0.5)
    for x in np.linspace(0.0, 4.0, 17):
        trail.record_pose(np.array([x, 0.0, 0.0]), 0.0, float(x))
    assert trail.start_return()
    ret_yaw, _, arrived = trail.compute_return_heading(np.array([4.0, 0.0, 0.0]))
    assert not arrived
    assert abs(abs(math.degrees(ret_yaw)) - 180.0) < 8.0


def test_system1_p99_latency_within_budget():
    """L3 性能硬指标：快通路单帧 P99 计算耗时必须低于 22ms"""
    stats = run_latency_benchmark(200)
    assert stats["total_p99_ms"] < 22.0


def test_config_loader_and_voxel_gap_and_export():
    """验证 YAML 配置加载、遮挡间隙不误报台阶、以及孪生体素摘要导出"""
    cfg = load_config()
    assert cfg.network.twin_ws_port == 8765
    assert abs(cfg.world_core.voxel_size_m - 0.10) < 1e-6
    assert abs(cfg.trust_guard.u_thresh - 0.45) < 1e-6
    assert cfg.calibration.min_floor_rtp == 18

    world = PersistentVoxelWorld()
    # 构造带 0.45m 遮挡间隙的 9° 平缓斜坡，验证不会因为间隙高度差误判为 STEP_UP
    xs1 = np.linspace(0.6, 1.2, 12)
    xs2 = np.linspace(1.7, 2.7, 16)
    xs = np.concatenate([xs1, xs2])
    ys = np.linspace(-0.4, 0.4, 12)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    px, py = gx.ravel(), gy.ravel()
    pz = (px - 0.6) * math.tan(math.radians(9.0))
    pts = np.stack([px, py, pz], axis=1).astype(np.float32)
    conf = np.full(pts.shape[0], 0.95, dtype=np.float32)
    world.integrate_point_cloud(pts, conf, np.zeros(3), timestamp=1.0)

    q = world.query_hand_sectors(np.zeros(3), yaw_deg_to_quat(0.0), now=1.2)
    assert q[1].terrain != "STEP_UP"
    exported = world.export_voxel_snapshot()
    assert len(exported) > 0 and {"x", "y", "z", "kind"}.issubset(exported[0].keys())


def test_record3d_quaternion_rotation():
    """验证 ARKit 6DoF 位姿四元数将前方点旋转 90° 后准确落入 TouchWorld +Y 左侧"""
    pts_arkit = np.array([[0.0, 0.0, -2.0]], dtype=np.float64)  # ARKit -Z 前方 2m
    half = math.radians(90.0) * 0.5
    # ARKit 绕 +Y 轴逆时针旋转 +90° 对应向左看
    pose_qwxyz = (math.cos(half), 0.0, math.sin(half), 0.0)
    pts_world, cam_yaw = arkit_pose_to_world_points(pts_arkit, pose_qwxyz, np.zeros(3))
    assert abs(pts_world[0, 0]) < 1e-4
    assert abs(pts_world[0, 1] - 2.0) < 1e-4
    assert abs(math.degrees(cam_yaw) - 90.0) < 1e-3


def test_semantic_assistant_and_calib_wizard():
    """验证 System-2 语义定位 (坡道/把手/障碍问答) 与 TW_MODE_CALIB 三列阶梯校准闭环"""
    engine = TouchWorldRuntimeEngine()
    engine.set_scenario("stairs", 0.0)
    res_ramp = engine.handle_voice_query("请帮我找无障碍坡道", now=0.2)
    assert res_ramp["target_xyz"] is not None
    assert len(res_ramp["voice_reply"]) <= 10
    assert engine.fsm.mode == InteractionMode.VOICE_MAGNET

    engine.set_scenario("glass", 1.0)
    res_handle = engine.handle_voice_query("找门把手", now=1.2)
    assert res_handle["target_xyz"] is not None
    assert "把手" in res_handle["voice_reply"]

    res_what = engine.handle_voice_query("前面挡路是啥", now=1.3)
    assert "玻璃门" in res_what["voice_reply"]

    # 30s 三列阶梯自适应校准
    wiz = engine.handle_calib_wizard("start")
    assert wiz["active"] and engine.fsm.mode == InteractionMode.CALIB
    pkt = engine.step_once(2.0)
    assert struct.unpack("<HBB", pkt[:4])[2] == int(InteractionMode.CALIB)
    assert engine.latest_twin_snapshot["rtp_9"][0] > 0
    assert engine.latest_twin_snapshot["rtp_9"][2] == 0

    engine.handle_calib_wizard("too_weak")  # 左列 12 -> 16
    engine.handle_calib_wizard("felt")      # 记录左=16，切中列
    engine.handle_calib_wizard("felt")      # 记录中=12，切右列
    wiz_done = engine.handle_calib_wizard("felt")  # 记录右=12，完成并退回巡航
    assert not wiz_done["active"] and wiz_done["completed"]
    assert engine.fsm.mode == InteractionMode.CRUISE
    assert engine.encoder.min_floor_rtp == 12


def test_bidirectional_udp_virtual_glove_and_watchdog():
    """验证虚拟 ESP32-S3 手套与上位机引擎双向 UDP 收发、双击返航触发与 300ms 看门狗失效保护"""
    engine = TouchWorldRuntimeEngine(glove_ip="127.0.0.1", glove_port=0, listen_port=0)
    engine.open_udp_socket("127.0.0.1")
    engine_listen_port = engine._udp_sock.getsockname()[1]

    glove = VirtualGloveSimulator(
        host_ip="127.0.0.1", host_port=engine_listen_port, listen_port=0, watchdog_ms=300.0
    )
    engine.glove_addr = ("127.0.0.1", glove.bound_port)
    engine.set_scenario("stairs", 0.0)

    try:
        # 1. 手套右偏 -30° 扫向无障碍坡道并发送上行遥测帧
        glove.send_uplink(yaw_deg=-30.0, btn_event=0, vbat_mv=4115)
        evts = engine.poll_uplink_udp(0.1)
        assert evts == []
        assert engine.vbat_mv == 4115

        pkt = engine.step_once(0.15)
        assert engine.send_downlink_udp(pkt, 0.15)
        assert glove.poll_downlink(0.16)
        assert glove.link_alive and glove.rx_count >= 1

        # 2. 手套双击食指侧键触发返航
        glove.send_uplink(yaw_deg=-30.0, btn_event=2)
        evts2 = engine.poll_uplink_udp(0.2)
        assert evts2 == [2]
        assert engine.fsm.mode == InteractionMode.RETURN

        # 3. 超过 300ms 未收包后虚拟手套看门狗触发安全归零
        glove.poll_downlink(0.60)
        assert not glove.link_alive
        assert glove.failsafe_triggered_count == 1
        assert sum(glove.latest_rtp_9) == 0
    finally:
        glove.close()
        engine.close_udp_socket()


def test_standalone_gateway_http_and_websocket():
    """端到端验证纯 Python HTTP/REST 与 RFC6455 WebSocket 孪生通道"""
    async def _run() -> None:
        ctrl = TouchWorldGatewayController(enable_udp=False)
        srv_impl = StandaloneTwinServer(
            http_handler=ctrl.handle_http_sync,
            ws_clients=ctrl.stdlib_clients,
            ws_message_handler=lambda msg: asyncio.sleep(0, result=ctrl.apply_command(msg)),
        )
        await ctrl.start()
        server = await asyncio.start_server(srv_impl.handle_client, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]

        try:
            def _http_get(path: str) -> tuple[int, str]:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=3.0) as r:
                    return r.status, r.read().decode("utf-8")

            def _http_post(path: str, data: dict) -> dict:
                req = urllib.request.Request(
                    f"http://127.0.0.1:{port}{path}",
                    data=json.dumps(data).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=3.0) as r:
                    return json.loads(r.read().decode("utf-8"))

            status_html, html_body = await asyncio.to_thread(_http_get, "/")
            assert status_html == 200 and "TouchWorld" in html_body

            _, health_raw = await asyncio.to_thread(_http_get, "/api/health")
            assert json.loads(health_raw)["status"] == "ok"

            calib_res = await asyncio.to_thread(_http_post, "/api/calib", {"min_floor_rtp": 22})
            assert calib_res["applied"]["min_floor_rtp"] == 22

            # WebSocket 握手与双向命令测试
            reader, writer = await asyncio.open_connection("127.0.0.1", port)
            ws_key = base64.b64encode(os.urandom(16)).decode("ascii")
            handshake = (
                f"GET /ws/twin HTTP/1.1\r\n"
                f"Host: 127.0.0.1:{port}\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {ws_key}\r\n"
                "Sec-WebSocket-Version: 13\r\n\r\n"
            ).encode("ascii")
            writer.write(handshake)
            await writer.drain()
            resp_head = await reader.readuntil(b"\r\n\r\n")
            assert b"101 Switching Protocols" in resp_head

            # 发送 masked 客户端 WS 帧切换工况至 glass
            payload = json.dumps({"type": "set_scenario", "scenario": "glass"}).encode("utf-8")
            mask = os.urandom(4)
            masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
            writer.write(struct.pack("!BB", 0x81, 0x80 | len(payload)) + mask + masked)
            await writer.drain()

            # 等待服务端推送切换为 glass 的孪生帧
            saw_glass = False
            for _ in range(15):
                frame = await asyncio.wait_for(read_ws_frame(reader), timeout=2.0)
                if frame is None:
                    break
                _, raw = frame
                snap = json.loads(raw.decode("utf-8"))
                if snap.get("scenario") == "glass" and snap.get("tremor_mask", 0) != 0:
                    saw_glass = True
                    break
            assert saw_glass
            writer.close()
        finally:
            server.close()
            await server.wait_closed()
            await ctrl.stop()

    asyncio.run(_run())


def test_record_and_replay_roundtrip():
    """验证工况录制与确定性离线回放工具闭环"""
    with tempfile.TemporaryDirectory() as tmp:
        jsonl_path = Path(tmp) / "glass_session.jsonl"
        rec_info = record_scenario_session(jsonl_path, scenario="glass", num_frames=40)
        assert rec_info["frames_recorded"] == 40
        rep_info = replay_session(jsonl_path, real_time=False)
        assert rep_info["frames_replayed"] == 40
        assert rep_info["blind_frames"] == 40
        assert rep_info["tremor_match_rate"] == 1.0
        assert rep_info["mismatched_frames"] == 0
