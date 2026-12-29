from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
import numpy as np

from server.gateway.runtime import TouchWorldRuntimeEngine
from server.sensors.sources import build_entrance_stairs_and_ramp_cloud

FRAME_PERIOD = 0.02
P99_BUDGET_MS = 22.0
OUTPUT_FIELDS = ("mode", "tremor_mask", "rtp_9")


def run_latency_benchmark(num_frames: int = 500) -> dict[str, float]:
    """
    L3 系统级实时链路耗时压测：
    统计完整 [点云体素融合 + 手背姿态射线采样 + 动态卡尔曼 CPA 评估 + TrustGuard + 20B CRC8 打包]
    P50 / P95 / P99 单帧计算耗时，不含硬件延迟。
    """
    if num_frames < 1:
        raise ValueError("Frame count must be positive")
    engine = TouchWorldRuntimeEngine()
    cloud_times_ms = []
    query_times_ms = []
    total_times_ms = []

    engine.tracker.update_observation(1, "pedestrian", np.array([2.2, 1.2]), 0.0)
    engine.tracker.update_observation(1, "pedestrian", np.array([2.15, 1.12]), 0.1)

    for i in range(num_frames):
        now = i * FRAME_PERIOD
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
    if num_frames < 1:
        raise ValueError("Frame count must be positive")
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    engine = TouchWorldRuntimeEngine()
    engine.set_scenario(scenario, 0.0)

    with out.open("w", encoding="utf-8") as fp:
        for i in range(num_frames):
            now = i * FRAME_PERIOD
            yaw_deg = 32.0 * math.sin(now * 2.2)
            engine.set_hand_yaw_deg(yaw_deg)
            engine.step_scenario_frame(now)
            engine.step_once(now, walking_speed_mps=0.0, palm_pitch_deg=0.0)
            # Rounding either input can change a pulse edge or a ray's voxel.
            rec = {
                "ts": now,
                "scenario": scenario,
                "user_pos": engine.user_pos.tolist(),
                "hand_yaw_deg": yaw_deg,
                **{f"expected_{k}": engine.latest_twin_snapshot[k] for k in OUTPUT_FIELDS},
            }
            if i == 0:
                rec["frame_count"] = num_frames
            fp.write(json.dumps(rec, ensure_ascii=False) + "\n")

    return {"output_path": str(out), "frames_recorded": num_frames, "scenario": scenario}


def _finite_number(value: object) -> bool:
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _read_frames(src: Path) -> list[dict]:
    """Read a single 50 Hz synthetic session, including pre-frame_count files."""
    frames = []
    with src.open(encoding="utf-8") as fp:
        for line_no, line in enumerate(fp, 1):
            if not line.strip():
                continue
            where = f"{src}:{line_no}"
            try:
                rec = json.loads(line)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{where}: {exc.msg}") from exc
            if not isinstance(rec, dict):
                raise ValueError(f"{where}: expected a JSON object")
            ts = rec.get("ts")
            if not _finite_number(ts) or abs(ts - len(frames) * FRAME_PERIOD) > 1e-9:
                raise ValueError(f"{where}: missing or out-of-order frame (ts={ts!r})")
            if rec.get("scenario") not in ("stairs", "ped", "glass") or (
                frames and rec["scenario"] != frames[0]["scenario"]
            ):
                raise ValueError(f"{where}: invalid or mixed scenario")
            pos = rec.get("user_pos")
            if not isinstance(pos, list) or len(pos) != 3 or not all(map(_finite_number, pos)):
                raise ValueError(f"{where}: invalid user_pos")
            if not _finite_number(rec.get("hand_yaw_deg")):
                raise ValueError(f"{where}: invalid hand_yaw_deg")
            if not isinstance(rec.get("expected_mode"), str):
                raise ValueError(f"{where}: invalid expected_mode")
            mask = rec.get("expected_tremor_mask")
            if type(mask) is not int or not 0 <= mask <= 7:
                raise ValueError(f"{where}: invalid expected_tremor_mask")
            rtp = rec.get("expected_rtp_9")
            if not isinstance(rtp, list) or len(rtp) != 9 or any(
                type(v) is not int or not 0 <= v <= 255 for v in rtp
            ):
                raise ValueError(f"{where}: invalid expected_rtp_9")
            frames.append(rec)
    if not frames:
        raise ValueError(f"Empty replay file: {src}")
    count = frames[0].get("frame_count", len(frames))
    if type(count) is not int or count != len(frames):
        raise ValueError(f"{src}: expected {count} frames, found {len(frames)}")
    return frames


def _write_viewer(path: Path, scenario: str, samples: list[dict]) -> None:
    """Embed verified samples as inert JSON. Only the viewer template contains code."""
    template = Path(__file__).with_name("replay_viewer.html.in").read_text(encoding="utf-8")
    data = json.dumps(
        {"scenario": scenario, "period": FRAME_PERIOD, "samples": samples},
        allow_nan=False, separators=(",", ":"),
    ).replace("<", "\\u003c")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as output:
        output.write(template.replace("__SESSION_DATA__", data))


def replay_session(
    input_path: str | Path, real_time: bool = False, *,
    expected_frames: int | None = None, html_path: str | Path | None = None,
) -> dict:
    """从 JSONL 回放录制的工况轨迹，复算引擎输出并统计一致性与耗时"""
    viewer = Path(html_path) if html_path is not None else None
    if viewer is not None:
        if viewer.suffix.lower() != ".html":
            raise ValueError("Viewer output must end in .html")
        if viewer.exists() and viewer.samefile(input_path):
            raise ValueError("Viewer output must differ from the recording")
    frames = _read_frames(Path(input_path))
    if expected_frames is not None and expected_frames != len(frames):
        raise ValueError(f"{input_path}: expected {expected_frames} frames, found {len(frames)}")
    engine = TouchWorldRuntimeEngine()
    engine.set_scenario(frames[0]["scenario"], 0.0)

    modes_seen: set[str] = set()
    blind_frames = 0
    errors = dict.fromkeys(OUTPUT_FIELDS, 0)
    mismatched_frames = 0
    first_mismatch = None
    latencies_ms: list[float] = []
    samples: list[dict] = []

    for index, rec in enumerate(frames, 1):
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
        changed = {}
        for field in OUTPUT_FIELDS:
            expected = rec[f"expected_{field}"]
            if snap[field] != expected:
                errors[field] += 1
                changed[field] = {"expected": expected, "actual": snap[field]}
        if changed:
            mismatched_frames += 1
            if first_mismatch is None:
                first_mismatch = {"frame": index, "ts": now, "differences": changed}
        if viewer is not None:
            samples.append({
                "ts": now, "yaw": rec["hand_yaw_deg"],
                **{key: snap[key] for key in OUTPUT_FIELDS},
                "differences": changed,
            })
        if real_time:
            time.sleep(FRAME_PERIOD)

    if viewer is not None:
        _write_viewer(viewer, frames[0]["scenario"], samples)
    return {
        "frames_replayed": len(frames),
        "modes_seen": sorted(modes_seen),
        "blind_frames": blind_frames,
        "tremor_match_rate": round(1 - errors["tremor_mask"] / len(frames), 4),
        "mismatched_frames": mismatched_frames,
        "mismatches_by_field": errors,
        "first_mismatch": first_mismatch,
        "replay_p99_ms": round(float(np.percentile(latencies_ms, 99)), 3),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="TouchWorld System-1 Benchmark & Replay Tool")
    parser.add_argument("--frames", type=int, help="Frames to generate (default 500) or require on replay")
    parser.add_argument("--scenario", default="stairs", choices=["stairs", "ped", "glass"])
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--record", type=Path, help="Record scenario JSONL to path")
    action.add_argument("--replay", type=Path, help="Replay scenario JSONL from path")
    parser.add_argument("--html", type=Path, help="Export a standalone replay viewer (requires --replay)")
    parser.add_argument("--realtime", action="store_true", help="Sleep 20ms per frame during replay")
    parser.add_argument("--json", action="store_true", help="Output machine-readable JSON")
    args = parser.parse_args()
    if args.frames is not None and args.frames < 1:
        parser.error("--frames must be positive")
    if args.html is not None and args.replay is None:
        parser.error("--html requires --replay")
    num_frames = args.frames or 500

    if args.record:
        res = record_scenario_session(args.record, scenario=args.scenario, num_frames=num_frames)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return

    if args.replay:
        try:
            res = replay_session(
                args.replay, real_time=args.realtime, expected_frames=args.frames, html_path=args.html
            )
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
        print(json.dumps(res, ensure_ascii=False, indent=2))
        if res["mismatched_frames"]:
            raise SystemExit(1)
        return

    report = run_latency_benchmark(num_frames)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(f"=== TouchWorld System-1 Latency Benchmark ({num_frames} Frames) ===")
        for k, v in report.items():
            print(f"  {k:24s}: {v:.3f}")
    if not report["total_p99_ms"] < P99_BUDGET_MS:
        print(f"System-1 P99 must be below {P99_BUDGET_MS} ms", file=sys.stderr)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
