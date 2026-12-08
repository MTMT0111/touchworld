from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time
import numpy as np

from server.gateway.runtime import TouchWorldRuntimeEngine
from server.sensors.sources import build_entrance_stairs_and_ramp_cloud


def run_latency_benchmark(num_frames: int = 500) -> dict[str, float]:
    """
    L3 系统级实时链路耗时压测：
    统计完整 [点云体素融合 + 手背姿态射线采样 + 动态卡尔曼 CPA 评估 + TrustGuard + 20B CRC8 打包]
    P50 / P95 / P99 单帧计算耗时，验证严格小于 22ms 预算（加上硬件起振 < 35ms）。
    """
    engine = TouchWorldRuntimeEngine()
    cloud_times_ms = []
    query_times_ms = []
    total_times_ms = []

    engine.tracker.update_observation(1, "pedestrian", np.array([2.2, 1.2]), 0.0)
    engine.tracker.update_observation(1, "pedestrian", np.array([2.15, 1.12]), 0.1)

    for i in range(num_frames):
        now = i * 0.02
        yaw = math.radians(30.0 * math.sin(now * 2.0))
        engine.hand_quat = (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))

        t_start = time.perf_counter()
        if i % 2 == 0:
            sf = build_entrance_stairs_and_ramp_cloud(now)
            t_c0 = time.perf_counter()
            engine.world.integrate_point_cloud(
                sf.points_world, sf.point_conf, sf.user_pos_xyz, now
            )
            cloud_times_ms.append((time.perf_counter() - t_c0) * 1000.0)

        t_q0 = time.perf_counter()
        _ = engine.step_once(now, walking_speed_mps=0.0, palm_pitch_deg=0.0)
        query_times_ms.append((time.perf_counter() - t_q0) * 1000.0)
        total_times_ms.append((time.perf_counter() - t_start) * 1000.0)

    arr = np.array(total_times_ms)
    return {
        "frames": float(num_frames),
        "voxel_update_p50_ms": float(np.percentile(cloud_times_ms, 50)),
        "raycast_encode_p50_ms": float(np.percentile(query_times_ms, 50)),
        "total_p50_ms": float(np.percentile(arr, 50)),
        "total_p95_ms": float(np.percentile(arr, 95)),
        "total_p99_ms": float(np.percentile(arr, 99)),
    }


def record_scenario_session(
    output_path: str | Path,
    scenario: str = "stairs",
    num_frames: int = 120,
) -> dict[str, int | str]:
    """录制离线可回放工况轨迹 JSONL（用于回归验证与舞台路演复盘）"""
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    engine = TouchWorldRuntimeEngine()
    engine.set_scenario(scenario, 0.0)

    with out.open("w", encoding="utf-8") as fp:
        for i in range(num_frames):
            now = i * 0.02
            yaw_deg = 32.0 * math.sin(now * 2.2)
            engine.set_hand_yaw_deg(yaw_deg)
            engine.step_scenario_frame(now)
            engine.step_once(now, walking_speed_mps=0.0, palm_pitch_deg=0.0)
            rec = {
                "ts": round(now, 4),
                "scenario": scenario,
                "user_pos": engine.user_pos.tolist(),
                "hand_yaw_deg": round(yaw_deg, 2),
                "expected_mode": engine.latest_twin_snapshot["mode"],
                "expected_tremor_mask": engine.latest_twin_snapshot["tremor_mask"],
                "expected_rtp_9": engine.latest_twin_snapshot["rtp_9"],
            }
            fp.write(json.dumps(rec, ensure_ascii=False) + "\n")

    return {"output_path": str(out), "frames_recorded": num_frames, "scenario": scenario}


def replay_session(input_path: str | Path, real_time: bool = False) -> dict[str, float | int | list[str]]:
    """从 JSONL 回放录制的工况轨迹，复算引擎输出并统计一致性与耗时"""
    src = Path(input_path)
    lines = [ln.strip() for ln in src.read_text(encoding="utf-8").splitlines() if ln.strip()]
    if not lines:
        raise ValueError(f"Empty replay file: {src}")

    engine = TouchWorldRuntimeEngine()
    first = json.loads(lines[0])
    engine.set_scenario(str(first.get("scenario", "stairs")), float(first.get("ts", 0.0)))

    modes_seen: set[str] = set()
    blind_frames = 0
    matched_tremor = 0
    latencies_ms: list[float] = []

    for ln in lines:
        rec = json.loads(ln)
        now = float(rec["ts"])
        engine.user_pos = np.asarray(rec["user_pos"], dtype=np.float64)
        engine.set_hand_yaw_deg(float(rec["hand_yaw_deg"]))

        t0 = time.perf_counter()
        engine.step_scenario_frame(now)
        engine.step_once(now, walking_speed_mps=0.0, palm_pitch_deg=0.0)
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)

        snap = engine.latest_twin_snapshot
        modes_seen.add(snap["mode"])
        if snap["tremor_mask"] != 0:
            blind_frames += 1
        if snap["tremor_mask"] == rec.get("expected_tremor_mask", snap["tremor_mask"]):
            matched_tremor += 1
        if real_time:
            time.sleep(0.02)

    return {
        "frames_replayed": len(lines),
        "modes_seen": sorted(modes_seen),
        "blind_frames": blind_frames,
        "tremor_match_rate": round(matched_tremor / len(lines), 4),
        "replay_p99_ms": round(float(np.percentile(latencies_ms, 99)), 3),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="TouchWorld System-1 Benchmark & Replay Tool")
    parser.add_argument("--frames", type=int, default=500)
    parser.add_argument("--scenario", default="stairs", choices=["stairs", "ped", "glass"])
    parser.add_argument("--record", type=str, default=None, help="Record scenario JSONL to path")
    parser.add_argument("--replay", type=str, default=None, help="Replay scenario JSONL from path")
    parser.add_argument("--realtime", action="store_true", help="Sleep 20ms per frame during replay")
    parser.add_argument("--json", action="store_true", help="Output machine-readable JSON")
    args = parser.parse_args()

    if args.record:
        res = record_scenario_session(args.record, scenario=args.scenario, num_frames=args.frames)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return

    if args.replay:
        res = replay_session(args.replay, real_time=args.realtime)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return

    report = run_latency_benchmark(args.frames)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(f"=== TouchWorld System-1 Latency Benchmark ({args.frames} Frames) ===")
        for k, v in report.items():
            print(f"  {k:24s}: {v:.3f}")


if __name__ == "__main__":
    main()
