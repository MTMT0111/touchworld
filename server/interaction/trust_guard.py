from __future__ import annotations
import math
from server.world_core.voxel_memory import SectorQueryResult


class EpistemicTrustGuard:
    """
    一票否决的反幻觉信任守护层 (TrustGuard)
    显式计算每个空间扇区的认知不确定度 u_t ∈ [0, 1]：
      u_t = 1 - c_depth * exp(-lambda * max(0, dt - tau_0)) * (1 - 0.85 * s_glass)
    一旦 u_t >= u_thresh (默认 0.45)，无论上层语义或几何判别如何畅通，
    强制截断并覆写为 9Hz 低幅沙沙微颤，提示用户伸出传统白杖物理探底。
    """

    def __init__(self, u_thresh: float = 0.45, tau_0: float = 3.0, lambda_decay: float = 0.35):
        self.u_thresh = u_thresh
        self.tau_0 = tau_0
        self.lambda_decay = lambda_decay

    def compute_uncertainty(self, sector: SectorQueryResult, now: float) -> float:
        c_clamped = min(1.0, max(0.0, sector.c_depth))
        s_clamped = min(1.0, max(0.0, sector.s_glass))
        age = max(0.0, now - sector.last_seen_ts)
        decay_dt = max(0.0, age - self.tau_0)
        freshness = math.exp(-self.lambda_decay * decay_dt)
        u_t = 1.0 - c_clamped * freshness * (1.0 - 0.85 * s_clamped)
        return min(1.0, max(0.0, u_t))

    def is_blind_zone(self, sector: SectorQueryResult, now: float) -> tuple[bool, float]:
        u_t = self.compute_uncertainty(sector, now)
        return (u_t >= self.u_thresh), u_t
