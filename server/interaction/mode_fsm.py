from __future__ import annotations
from dataclasses import dataclass
import enum
import math
import numpy as np


class InteractionMode(enum.IntEnum):
    CRUISE = 0         # 默认态：静默虚拟盲道巡航 (Silence-is-Safe)
    PROBE = 1          # 手势触发态：停步抬手平举主动摸未来地形
    VOICE_MAGNET = 2   # 长按语音态：高价值微目标触觉磁吸 + <=10字极简问答
    RETURN = 3         # 双击返航态：空间面包屑逆向触觉牵引
    CALIB = 4          # 开机 30 秒自适应皮肤敏感度校准


@dataclass
class MagnetTarget:
    label: str
    pos_xyz: np.ndarray
    short_voice_reply: str  # 严格约束 <= 10 个汉字，零听觉遮蔽


def wrap_angle_rad(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


_PUNCT_CHARS = set("，。！？；：、,.!?;:\"'“”‘’()（）[]【】 ")


def enforce_ten_char_voice_budget(raw_reply: str) -> str:
    """硬性截断并清洗大模型回答，确保语音播报有效汉字/字符不超过 10 个"""
    first_sentence = raw_reply.strip().replace("\n", " ").split("。")[0].strip()
    out_chars: list[str] = []
    effective_count = 0
    for ch in first_sentence:
        if ch in _PUNCT_CHARS:
            if out_chars and ch not in (" ", "\t"):
                out_chars.append(ch)
            continue
        if effective_count >= 10:
            break
        out_chars.append(ch)
        effective_count += 1
    result = "".join(out_chars).strip("，。！？；：、,.!?;: ")
    return result


class AdaptiveCalibrationSession:
    """
    30 秒自适应手背皮肤敏感度校准状态机 (TW_MODE_CALIB = 4)
    分左/中/右三列执行递增阶梯起振探测，自动求解起振底噪 min_floor_rtp 与三列均衡增益。
    """

    def __init__(self):
        self.active: bool = False
        self.col_idx: int = 0          # 0=左, 1=中, 2=右
        self.probe_amp: int = 12
        self.thresholds_rtp: list[int] = [18, 18, 18]
        self.completed: bool = False

    def start(self) -> dict:
        self.active = True
        self.completed = False
        self.col_idx = 0
        self.probe_amp = 12
        self.thresholds_rtp = [18, 18, 18]
        return self.status()

    def step_feedback(self, feedback: str) -> dict:
        """
        feedback: "too_weak" | "felt" | "too_strong" | "cancel"
        """
        if feedback == "cancel":
            self.active = False
            return self.status()
        if not self.active:
            return self.status()

        if feedback == "too_weak":
            self.probe_amp = min(48, self.probe_amp + 4)
        elif feedback == "too_strong":
            self.probe_amp = max(6, self.probe_amp - 4)
        elif feedback == "felt":
            self.thresholds_rtp[self.col_idx] = self.probe_amp
            self.col_idx += 1
            if self.col_idx >= 3:
                self.active = False
                self.completed = True
            else:
                self.probe_amp = 12
        return self.status()

    def current_pulse(self) -> tuple[int, int] | None:
        if not self.active:
            return None
        return (self.col_idx, self.probe_amp)

    def recommended_calibration(self) -> dict[str, float | int]:
        mean_th = sum(self.thresholds_rtp) / 3.0
        min_floor = max(6, min(42, min(self.thresholds_rtp)))
        gains = [
            round(max(0.65, min(1.50, th / max(10.0, mean_th))), 2)
            for th in self.thresholds_rtp
        ]
        return {
            "gain_left": gains[0],
            "gain_center": gains[1],
            "gain_right": gains[2],
            "min_floor_rtp": int(min_floor),
        }

    def status(self) -> dict:
        col_names = ["左列 (M1/M7)", "中列 (M2/M8)", "右列 (M3/M9)"]
        return {
            "active": self.active,
            "completed": self.completed,
            "col_idx": min(2, self.col_idx),
            "col_name": col_names[min(2, self.col_idx)],
            "probe_amp": self.probe_amp,
            "thresholds_rtp": list(self.thresholds_rtp),
            "recommended": self.recommended_calibration(),
        }


class TouchWorldModeFSM:
    """
    围绕真实视障出行痛点的四模态功能状态机 (食指单键盲操 + 停步手势自动感知)
    """

    def __init__(
        self,
        corridor_yaw_tol_deg: float = 12.0,
        hover_trigger_sec: float = 0.40,
        magnet_lock_deg: float = 8.0,
    ):
        self.corridor_yaw_tol_deg = corridor_yaw_tol_deg
        self.hover_trigger_sec = hover_trigger_sec
        self.magnet_lock_deg = magnet_lock_deg

        self.mode: InteractionMode = InteractionMode.CRUISE
        self.magnet_target: MagnetTarget | None = None
        self._hover_since: float | None = None
        self.yaw_zero_offset: float = 0.0

    def handle_button_event(
        self,
        btn_evt: int,
        current_raw_yaw: float,
        start_breadcrumb_cb=None,
    ) -> str | None:
        """
        处理上行遥测帧中的食指侧键事件:
        1=单击(航向归零或退出子模式), 2=双击(切换面包屑返航), 3=长按开始录音, 4=长按结束
        """
        if btn_evt == 1:  # 单击
            if self.mode in (InteractionMode.VOICE_MAGNET, InteractionMode.RETURN, InteractionMode.CALIB):
                self.mode = InteractionMode.CRUISE
                self.magnet_target = None
                self._hover_since = None
                return "巡航恢复"
            self.yaw_zero_offset = current_raw_yaw
            return "正前已校准"

        if btn_evt == 2:  # 双击：一键空间面包屑返航
            if self.mode == InteractionMode.RETURN:
                self.mode = InteractionMode.CRUISE
                return "结束返航"
            ok = True if start_breadcrumb_cb is None else bool(start_breadcrumb_cb())
            if ok:
                self.mode = InteractionMode.RETURN
                return "原路返航"
            return "轨迹不足"

        if btn_evt == 3:  # 长按按下
            self.mode = InteractionMode.VOICE_MAGNET
            return None

        return None

    def set_voice_query_result(self, label: str, target_xyz: np.ndarray | None, llm_phrase: str) -> str:
        """注入慢通路 VLM 语义定位与十字极简语音回复"""
        short_reply = enforce_ten_char_voice_budget(llm_phrase)
        if target_xyz is not None:
            self.magnet_target = MagnetTarget(
                label=label,
                pos_xyz=np.asarray(target_xyz, dtype=np.float64),
                short_voice_reply=short_reply,
            )
            self.mode = InteractionMode.VOICE_MAGNET
        else:
            # 仅询问障碍属性（无磁吸目标），播报 10 字短语后即刻退回静默触觉态
            self.magnet_target = None
            if self.mode == InteractionMode.VOICE_MAGNET:
                self.mode = InteractionMode.CRUISE
        return short_reply

    def update_motion_context(
        self,
        walking_speed_mps: float,
        palm_pitch_deg: float,
        now: float,
    ) -> InteractionMode:
        """
        自动识别“停步平举手掌摸地形”与“迈步恢复静默巡航”：
        仅在 CRUISE 与 PROBE 两态之间无感切换，不打断用户主动发起的返航或寻物磁吸。
        """
        if self.mode not in (InteractionMode.CRUISE, InteractionMode.PROBE):
            self._hover_since = None
            return self.mode

        is_stopped_and_flat = (walking_speed_mps < 0.18) and (-18.0 <= palm_pitch_deg <= 22.0)
        if is_stopped_and_flat:
            if self._hover_since is None:
                self._hover_since = now
            elif (now - self._hover_since) >= self.hover_trigger_sec:
                self.mode = InteractionMode.PROBE
        else:
            self._hover_since = None
            if walking_speed_mps >= 0.28 and self.mode == InteractionMode.PROBE:
                self.mode = InteractionMode.CRUISE

        return self.mode

    def compute_steering_delta_deg(
        self,
        current_yaw_rad: float,
        target_yaw_rad: float,
    ) -> float:
        """计算目标方向相对当前手掌/身体朝向的偏航角误差（度，正值代表目标在左侧，负值在右侧）"""
        return math.degrees(wrap_angle_rad(target_yaw_rad - current_yaw_rad))
