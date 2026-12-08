from __future__ import annotations
from dataclasses import dataclass
import math
import struct
from server.world_core.voxel_memory import SectorQueryResult
from server.interaction.trust_guard import EpistemicTrustGuard
from server.interaction.mode_fsm import InteractionMode


DOWNLINK_MAGIC = 0xAA55
UPLINK_MAGIC = 0x55AA


@dataclass
class UplinkTelemetry:
    seq: int
    btn_event: int
    quat_wxyz: tuple[float, float, float, float]
    vbat_mv: int
    imu_accuracy: int


def crc8_poly07(data: bytes) -> int:
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


class HapticWaveformEncoder:
    """
    静默优先四态触觉编码器 + 2x3 黄金阵列远近等功率插值器
    输出与 ESP32-S3 固件字节级严格对齐的 20 Byte 二进制 UDP 帧。
    """

    def __init__(
        self,
        trust_guard: EpistemicTrustGuard | None = None,
        gains_lcr: tuple[float, float, float] = (1.0, 1.0, 1.0),
        min_floor_rtp: int = 18,
    ):
        self.trust_guard = trust_guard or EpistemicTrustGuard()
        self.gains_lcr = gains_lcr
        self.min_floor_rtp = min_floor_rtp
        self.seq = 0

    def apply_skin_gain(self, col_idx_012: int, raw_amp: float) -> int:
        if raw_amp <= 1.0:
            return 0
        scaled = raw_amp * self.gains_lcr[col_idx_012]
        calibrated = self.min_floor_rtp + (127 - self.min_floor_rtp) * (scaled / 127.0)
        return int(min(127, max(0, round(calibrated))))

    def interpolate_2x3_equal_power(
        self,
        col_idx_012: int,
        base_amp: float,
        dist_m: float,
    ) -> tuple[int, int]:
        """
        将 [0.8m, 2.5m] 纵深距离按等功率正余弦曲线映射至近排与远排马达：
        A_near^2 + A_far^2 = A_0^2，消除中距能量凹陷。
        """
        if base_amp <= 1.0:
            return 0, 0
        eta = min(1.0, max(0.0, (dist_m - 0.8) / (2.5 - 0.8)))
        raw_near = base_amp * math.cos(0.5 * math.pi * eta)
        raw_far = base_amp * math.sin(0.5 * math.pi * eta)
        return (
            self.apply_skin_gain(col_idx_012, raw_near),
            self.apply_skin_gain(col_idx_012, raw_far),
        )

    def synthesize_downlink_frame(
        self,
        sectors_lcr: list[SectorQueryResult],
        mode: InteractionMode,
        now: float,
        steering_delta_deg: float = 0.0,
        corridor_tol_deg: float = 12.0,
        magnet_lock_deg: float = 8.0,
        calib_pulse: tuple[int, int] | None = None,
    ) -> tuple[bytes, list[int], int]:
        """
        合成 20 Byte 下行控制帧，同时返回 (udp_bytes, rtp_9slots, tremor_mask) 供 TwinUI 显示。
        """
        rtp = [0] * 9
        tremor_mask = 0
        pulse_flags = 0

        if mode == InteractionMode.CALIB:
            # 30秒皮肤敏感度校准态：仅在指定列输出节律性试探脉冲
            cal_col, cal_amp = calib_pulse if calib_pulse is not None else (1, 24)
            cal_col = max(0, min(2, int(cal_col)))
            cal_gate = 1.0 if (now % 0.65) < 0.28 else 0.0
            out_amp = int(min(127, max(0, round(cal_amp * cal_gate))))
            rtp[cal_col] = out_amp
            rtp[cal_col + 6] = out_amp
            pulse_flags = 0x20
            self.seq = (self.seq + 1) & 0xFF
            header_and_body = struct.pack(
                "<HBB9B3B3x",
                DOWNLINK_MAGIC,
                self.seq,
                int(mode),
                *rtp,
                tremor_mask,
                pulse_flags,
                0,
            )
            crc = crc8_poly07(header_and_body)
            return header_and_body + struct.pack("<B", crc), rtp, tremor_mask

        # 9Hz 沙沙微颤门控方波 (55ms 开 / 55ms 关)
        gate_9hz = 1.0 if (int(now * 18.0) % 2 == 0) else 0.0
        # 台阶/硬障碍高对比度双顿挫脉冲 (70ms 强振 + 50ms 制动 + 70ms 强振 + 160ms 留白)
        t_mod = now % 0.35
        gate_double_pulse = 1.0 if (t_mod < 0.07 or 0.12 <= t_mod < 0.19) else 0.0
        # 轻柔纠偏呼吸脉冲
        gate_nudge = 1.0 if (now % 0.50) < 0.11 else 0.0

        for idx, sec in enumerate(sectors_lcr[:3]):  # 0=左, 1=中, 2=右
            far_slot, near_slot = idx, idx + 6
            is_blind, _ = self.trust_guard.is_blind_zone(sec, now)

            # [最高优先级] TrustGuard 一票否决：玻璃反光/低回波/超期记忆 -> 9Hz 沙沙微颤
            if is_blind:
                amp = self.apply_skin_gain(idx, 54.0 * gate_9hz)
                rtp[near_slot] = amp
                rtp[far_slot] = amp
                tremor_mask |= (1 << idx)
                continue

            # 动态碰撞风险或近距硬障碍/下台阶悬空在所有模式下均立即触发警报
            urgent_hazard = sec.ttc_risk or (
                sec.terrain in ("STEP_UP", "STEP_DOWN", "OBSTACLE") and sec.distance_m <= 1.35
            )

            if mode == InteractionMode.CRUISE and not urgent_hazard:
                # 静默虚拟盲道巡航：走正 (±12° 内) 且前方无紧急风险时保持绝对零震动
                if steering_delta_deg > corridor_tol_deg and idx == 0:
                    # 目标走廊偏左 -> 轻敲左侧边缘引导向左微调
                    rtp[near_slot] = self.apply_skin_gain(0, 68.0 * gate_nudge)
                    pulse_flags |= 0x01
                elif steering_delta_deg < -corridor_tol_deg and idx == 2:
                    # 目标走廊偏右 -> 轻敲右侧边缘引导向右微调
                    rtp[near_slot] = self.apply_skin_gain(2, 68.0 * gate_nudge)
                    pulse_flags |= 0x02
                continue

            if mode in (InteractionMode.VOICE_MAGNET, InteractionMode.RETURN) and not urgent_hazard:
                # 微目标触觉磁吸 / 面包屑返航牵引
                if abs(steering_delta_deg) <= magnet_lock_deg:
                    if idx == 1:
                        # 对准目标中心 ±8° 内：正中清脆锁定脉冲
                        lock_gate = 1.0 if (now % 0.60) < 0.08 else 0.0
                        amp = self.apply_skin_gain(1, 105.0 * lock_gate)
                        rtp[near_slot], rtp[far_slot] = amp, amp
                        pulse_flags |= 0x04
                elif steering_delta_deg > magnet_lock_deg and idx == 0:
                    rtp[near_slot] = self.apply_skin_gain(0, 82.0 * gate_nudge)
                    rtp[far_slot] = self.apply_skin_gain(0, 58.0 * gate_nudge)
                elif steering_delta_deg < -magnet_lock_deg and idx == 2:
                    rtp[near_slot] = self.apply_skin_gain(2, 82.0 * gate_nudge)
                    rtp[far_slot] = self.apply_skin_gain(2, 58.0 * gate_nudge)
                continue

            # PROBE 停步摸图态 (或任何模式下的紧急台阶/动态碰撞风险)
            if sec.terrain == "CLEAR" and not sec.ttc_risk:
                continue
            if sec.terrain in ("STEP_UP", "STEP_DOWN", "OBSTACLE") or sec.ttc_risk:
                near_a, far_a = self.interpolate_2x3_equal_power(
                    idx, 118.0 * gate_double_pulse, sec.distance_m
                )
                rtp[near_slot], rtp[far_slot] = near_a, far_a
                pulse_flags |= 0x08
            elif sec.terrain == "RAMP":
                # 由近排向远排平滑递推的渐强流水波 (625ms 一周期)
                sweep_phase = (now * 1.6) % 1.0
                virtual_d = 0.8 + sweep_phase * 1.7
                near_a, far_a = self.interpolate_2x3_equal_power(
                    idx, 96.0 * (0.55 + 0.45 * sweep_phase), virtual_d
                )
                rtp[near_slot], rtp[far_slot] = near_a, far_a
                pulse_flags |= 0x10

        self.seq = (self.seq + 1) & 0xFF
        header_and_body = struct.pack(
            "<HBB9B3B3x",
            DOWNLINK_MAGIC,
            self.seq,
            int(mode),
            *rtp,
            tremor_mask,
            pulse_flags,
            0,
        )
        crc = crc8_poly07(header_and_body)
        return header_and_body + struct.pack("<B", crc), rtp, tremor_mask

    @staticmethod
    def parse_uplink_frame(packet: bytes) -> UplinkTelemetry:
        if len(packet) != 24:
            raise ValueError(f"Expected 24-byte uplink frame, got {len(packet)}")
        calc_crc = crc8_poly07(packet[:23])
        magic, seq, btn_evt, qw, qx, qy, qz, vbat_mv, imu_acc, pkt_crc = struct.unpack(
            "<HBBffffHBB", packet
        )
        if magic != UPLINK_MAGIC:
            raise ValueError(f"Invalid uplink magic: {hex(magic)}")
        if calc_crc != pkt_crc:
            raise ValueError(f"Uplink CRC8 mismatch: {calc_crc} != {pkt_crc}")
        return UplinkTelemetry(
            seq=seq,
            btn_event=btn_evt,
            quat_wxyz=(qw, qx, qy, qz),
            vbat_mv=vbat_mv,
            imu_accuracy=imu_acc,
        )
