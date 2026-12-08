from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import urllib.request
import numpy as np

from server.interaction.mode_fsm import enforce_ten_char_voice_budget
from server.interaction.trust_guard import EpistemicTrustGuard
from server.world_core.dynamic_tracker import CounterfactualDynamicTracker
from server.world_core.voxel_memory import PersistentVoxelWorld, SectorQueryResult


@dataclass
class SemanticQueryResult:
    label: str
    target_xyz: np.ndarray | None
    voice_reply: str
    source: str = "world_core"


class SemanticQueryAssistant:
    """
    TouchWorld 慢通路语义定位与十字极简语音问答引擎 (System 2)
    优先基于本地持久三维体素世界核与动态追踪状态做零幻觉几何解析；
    当配置了兼容 OpenAI/VLM 的环境变量接口时，可选协同调用视觉语言模型并强制收敛至 <= 10 字。
    """

    def __init__(self, vlm_timeout_sec: float = 2.5):
        self.vlm_timeout_sec = vlm_timeout_sec
        self.micro_landmarks: dict[str, np.ndarray] = {}

    def register_landmark(self, label: str, pos_xyz: np.ndarray) -> None:
        self.micro_landmarks[label] = np.asarray(pos_xyz, dtype=np.float64).copy()

    def clear_landmarks(self) -> None:
        self.micro_landmarks.clear()

    def _direction_phrase(self, user_pos: np.ndarray, hand_yaw_rad: float, target_xyz: np.ndarray) -> str:
        vec = target_xyz[:2] - user_pos[:2]
        tgt_yaw = math.atan2(float(vec[1]), float(vec[0]))
        delta_deg = math.degrees((tgt_yaw - hand_yaw_rad + math.pi) % (2.0 * math.pi) - math.pi)
        if abs(delta_deg) <= 10.0:
            return "正前"
        return "左侧" if delta_deg > 0 else "右侧"

    def _find_ramp_centroid(self, world: PersistentVoxelWorld, user_pos: np.ndarray) -> np.ndarray | None:
        obs_ix, obs_iy = np.where(world.observed)
        if obs_ix.size == 0:
            return None
        grad_x, grad_y = world._observed_height_gradients()
        slopes = np.degrees(np.arctan(np.hypot(grad_x[obs_ix, obs_iy], grad_y[obs_ix, obs_iy])))
        heights = world.height_m[obs_ix, obs_iy]
        spans = world.z_span_m[obs_ix, obs_iy]
        ramp_mask = (
            (slopes >= world.ramp_min_deg)
            & (slopes <= world.ramp_max_deg)
            & (heights > 0.02)
            & (spans < world.obstacle_height_m)
        )
        if not np.any(ramp_mask):
            return None
        rx = world.origin_xy[0] + (obs_ix[ramp_mask] + 0.5) * world.voxel_size
        ry = world.origin_xy[1] + (obs_iy[ramp_mask] + 0.5) * world.voxel_size
        rz = heights[ramp_mask]
        # 优先选取距离用户最近的坡道入口四分之一集群
        dists = np.hypot(rx - user_pos[0], ry - user_pos[1])
        keep = dists <= np.percentile(dists, 35) + 0.15
        return np.array([float(np.mean(rx[keep])), float(np.mean(ry[keep])), float(np.mean(rz[keep]))], dtype=np.float64)

    def _find_glass_handle_target(self, world: PersistentVoxelWorld) -> np.ndarray | None:
        if "door_handle" in self.micro_landmarks:
            return self.micro_landmarks["door_handle"].copy()
        gx, gy = np.where(world.s_glass >= 0.5)
        if gx.size == 0:
            return None
        wx = world.origin_xy[0] + (gx + 0.5) * world.voxel_size
        wy = world.origin_xy[1] + (gy + 0.5) * world.voxel_size
        # 玻璃门默认取右侧门边作为门把手先验锚点
        x_mid = float(np.median(wx))
        y_right = float(np.min(wy) + 0.15)
        return np.array([x_mid, y_right, 0.90], dtype=np.float64)

    def _try_optional_vlm(self, query: str, scene_summary: str) -> str | None:
        api_key = os.environ.get("TOUCHWORLD_VLM_API_KEY", "").strip()
        base_url = os.environ.get("TOUCHWORLD_VLM_BASE_URL", "").strip()
        model = os.environ.get("TOUCHWORLD_VLM_MODEL", "gpt-4o-mini").strip()
        if not api_key or not base_url:
            return None
        endpoint = base_url.rstrip("/") + "/chat/completions"
        payload = {
            "model": model,
            "temperature": 0.1,
            "max_tokens": 32,
            "messages": [
                {
                    "role": "system",
                    "content": "你是导盲触觉手套语音助手。只允许用不超过10个汉字回答方位或风险，禁止客套话。",
                },
                {
                    "role": "user",
                    "content": f"空间状态: {scene_summary}。用户问: {query}",
                },
            ],
        }
        req = urllib.request.Request(
            endpoint,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {api_key}",
            },
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.vlm_timeout_sec) as resp:
                body = json.loads(resp.read().decode("utf-8"))
            text = body["choices"][0]["message"]["content"]
            return enforce_ten_char_voice_budget(str(text))
        except Exception:
            return None

    def resolve_query(
        self,
        query: str,
        world: PersistentVoxelWorld,
        tracker: CounterfactualDynamicTracker,
        trust_guard: EpistemicTrustGuard,
        sectors_lcr: list[SectorQueryResult],
        user_pos: np.ndarray,
        hand_yaw_rad: float,
        now: float,
    ) -> SemanticQueryResult:
        q = query.strip().lower()

        if any(tok in q for tok in ("坡道", "斜坡", "无障碍", "ramp")):
            ramp_xyz = self._find_ramp_centroid(world, user_pos)
            if ramp_xyz is not None:
                dir_str = self._direction_phrase(user_pos, hand_yaw_rad, ramp_xyz)
                reply = enforce_ten_char_voice_budget(f"{dir_str}发现缓坡")
                return SemanticQueryResult("ramp_entry", ramp_xyz, reply, "world_core")
            return SemanticQueryResult("ramp_entry", None, enforce_ten_char_voice_budget("暂未发现缓坡"), "world_core")

        if any(tok in q for tok in ("把手", "门", "handle", "door")):
            handle_xyz = self._find_glass_handle_target(world)
            if handle_xyz is not None:
                dir_str = self._direction_phrase(user_pos, hand_yaw_rad, handle_xyz)
                reply = enforce_ten_char_voice_budget(f"玻璃门把手在{dir_str[0]}")
                return SemanticQueryResult("door_handle", handle_xyz, reply, "world_core")
            return SemanticQueryResult("door_handle", None, enforce_ten_char_voice_budget("未见门把手"), "world_core")

        # 通用障碍与风险问答 ("前面挡路是啥" / "what")
        center = sectors_lcr[1] if len(sectors_lcr) >= 2 else sectors_lcr[0]
        is_blind, _ = trust_guard.is_blind_zone(center, now)
        if is_blind or center.s_glass >= 0.5:
            summary = "透明玻璃门或反光低回波盲区"
            fallback = "透明玻璃门伸杖探"
        elif center.ttc_risk:
            summary = "前方动态行人斜穿存在交汇碰撞风险"
            fallback = "左前行人斜穿慢行"
        elif center.terrain == "STEP_UP":
            summary = f"前方{center.distance_m:.1f}米有上行台阶"
            fallback = "上行台阶可右绕坡道"
        elif center.terrain == "STEP_DOWN":
            summary = f"前方{center.distance_m:.1f}米有下台阶落差"
            fallback = "前方下台阶小心探底"
        elif center.terrain == "RAMP":
            summary = f"前方{center.distance_m:.1f}米为连续缓坡"
            fallback = "前方连续缓坡可通行"
        elif center.terrain == "OBSTACLE":
            summary = f"前方{center.distance_m:.1f}米有立柱硬障碍"
            fallback = "前方硬障碍请绕行"
        else:
            risk, _, _ = tracker.evaluate_cpa_risk(user_pos[:2], hand_yaw_rad)
            if risk:
                summary = "前方有横穿行人"
                fallback = "前方行人横穿慢行"
            else:
                summary = "前方净空畅通"
                fallback = "前方净空可直行"

        vlm_reply = self._try_optional_vlm(query, summary)
        if vlm_reply:
            return SemanticQueryResult("scene_query", None, vlm_reply, "vlm_api")
        return SemanticQueryResult("scene_query", None, enforce_ten_char_voice_budget(fallback), "world_core")
